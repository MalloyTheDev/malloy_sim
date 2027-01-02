#include <test_check.hpp>

#include "scenario_numbers.hpp"
#include "scenario_test_tools.hpp"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/problems.hpp>

// Why a world refuses a scenario, by object and value (issue #71), and what it
// accepts but is probably a mistake.
int problem_tests(); // called by main() in scenario_tests.cpp

namespace
{
using namespace malloy::scenario;
using malloy::math::Quat;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;
using malloy::sim_core::StepStatus;
using scenario_test_tools::all_types;
using scenario_test_tools::parsed;
using scenario_test_tools::Random;
using scenario_test_tools::random_scenario;

constexpr Real inf = std::numeric_limits<Real>::infinity();
constexpr Real nan = std::numeric_limits<Real>::quiet_NaN();

using Reasons = std::vector<std::string>;

Reasons described(ScenarioType type, const std::vector<Problem>& problems)
{
    Reasons out;
    for (const Problem& problem : problems)
    {
        out.push_back(describe(type, problem));
    }
    return out;
}

// Whether the list is the expected one, printed when it is not.
bool same(const Reasons& got, const Reasons& expected, const std::string& about)
{
    if (got != expected)
    {
        std::cerr << "for: " << about << "\n  expected:\n";
        for (const std::string& line : expected)
        {
            std::cerr << "    " << line << '\n';
        }
        std::cerr << "  got:\n";
        for (const std::string& line : got)
        {
            std::cerr << "    " << line << '\n';
        }
    }
    return got == expected;
}

bool refused(const Scenario& s, const Reasons& expected, const std::string& about)
{
    if (validate(s) == StepStatus::Ok)
    {
        std::cerr << "this was not refused: " << about << '\n';
        return false;
    }
    return same(described(s.type, problems(s)), expected, about);
}

const std::string stiff = "too stiff for this timestep: lower dt, its stiffness or its "
                          "damping, or make its nodes heavier";
const std::string stiff_together =
    "the springs that share a node are too stiff together for this timestep: lower dt, their "
    "stiffness or their damping";
const std::string not_solid =
    "one moment of inertia is larger than the other two together, which no solid body has";

// The values a file can hold, each in a file that is valid but for it. The good
// object in front shows that the right one is named.
int test_refused_files()
{
    struct Case
    {
        std::string line;
        Reasons reasons;
    };
    struct Type
    {
        std::string good; // a file with one good object
        std::vector<Case> cases;
    };
    const std::vector<Case> gravity{
        {"g -1", {"g must be 0 or more"}},
        {"softening -0.5", {"softening must be 0 or more"}},
        {"softening 1e200", {"softening is too large"}}};
    const std::vector<Case> contact{{"restitution -0.1", {"restitution must be from 0 to 1"}},
                                    {"restitution 1.5", {"restitution must be from 0 to 1"}},
                                    {"friction -2", {"friction must be 0 or more"}}};
    const std::vector<Case> softened{{"softening -0.5", {"softening must be 0 or more"}},
                                     {"softening 1e200", {"softening is too large"}}};
    const std::string wide = "diameter is larger than the space between the walls";
    const std::string energy = "kinetic energy is too large for a number to hold";

    std::vector<Type> types{
        {"type nbody\nbody 1 0 0 0 0\n",
         {{"body 0 1 2 3 4", {"Body 1: mass must be above 0"}},
          {"body -3 1 2 3 4", {"Body 1: mass must be above 0"}},
          {"body 2 1 1e200 3 4", {"Body 1: position is too far out"}},
          {"body 2 1 2 1e160 4", {"Body 1: velocity is too large"}},
          {"body -2 1e200 2 1e200 4",
           {"Body 1: mass must be above 0", "Body 1: position is too far out",
            "Body 1: velocity is too large"}}}},
        {"type nbody3d\nbody3 1 0 0 0 0 0 0\n",
         {{"body3 0 1 2 3 4 5 6", {"Body 1: mass must be above 0"}},
          {"body3 2 1 2 1e200 4 5 6", {"Body 1: position is too far out"}},
          {"body3 2 1 2 3 4 5 -1e200", {"Body 1: velocity is too large"}}}},
        {"type particles\nparticle 1 0.25 0 0 0 0\n",
         {{"particle 0 0.1 0.5 0 1 2", {"Particle 1: mass must be above 0"}},
          {"particle 2 -0.1 0.5 0 1 2", {"Particle 1: radius must be 0 or more"}},
          {"particle 2 0.1 1e200 0 1 2", {"Particle 1: position is too far out"}},
          {"particle 2 0.1 0.5 0 1 1e200", {"Particle 1: velocity is too large"}},
          {"particle 2 1.5 0 0 1 2", {"Particle 1: " + wide}},
          {"bounds -3 -0.2 3 0.2", {"Particle 0: " + wide}},
          {"bounds 3 -1 -3 1", {"the walls' minimum must not be above their maximum"}},
          {"wall_temperature max_y -1", {"wall temperatures must be 0 or more"}}}},
        {"type particles3d\nparticle3 1 0.25 0 0 0 0 0 0\n",
         {{"particle3 0 0.1 0.5 0 0 1 2 3", {"Particle 1: mass must be above 0"}},
          {"particle3 2 -0.1 0.5 0 0 1 2 3", {"Particle 1: radius must be 0 or more"}},
          {"particle3 2 0.1 0.5 0 1e200 1 2 3", {"Particle 1: position is too far out"}},
          {"particle3 2 0.1 0.5 0 0 1 2 1e200", {"Particle 1: velocity is too large"}},
          {"particle3 2 1.5 0 0 0 1 2 3", {"Particle 1: " + wide}},
          {"bounds3 -3 -3 -0.2 3 3 0.2", {"Particle 0: " + wide}},
          {"bounds3 -1 -1 3 1 1 -3", {"the walls' minimum must not be above their maximum"}},
          {"wall_temperature min_z -1", {"wall temperatures must be 0 or more"}}}},
        {"type rigid\nrigid_body 1 1 0 0 0 0 0 0 0 0 0\n",
         {{"rigid_body 0 1 0.5 0 0 1 2 0.3 0 0 0", {"Body 1: mass must be above 0"}},
          {"rigid_body 2 0 0.5 0 0 1 2 0.3 0 0 0", {"Body 1: moment of inertia must be above 0"}},
          {"rigid_body 2 1 -0.5 0 0 1 2 0.3 0 0 0", {"Body 1: radius must be 0 or more"}},
          {"rigid_body 2 1 0.5 0 1e200 1 2 0.3 0 0 0",
           {"Body 1: center of mass is too far from the body"}},
          {"rigid_body 2 1 0.5 0 0 1e200 2 0.3 0 0 0", {"Body 1: position is too far out"}},
          {"rigid_body 2 1 0.5 0 0 1 2 0.3 0 1e200 0", {"Body 1: velocity is too large"}},
          {"rigid_body 1e300 1 0.5 0 0 1 2 0.3 1e10 0 0", {"Body 1: " + energy}},
          {"rigid_body 2 1e300 0.5 0 0 1 2 0.3 0 0 1e10", {"Body 1: " + energy}},
          {"rigid_static -0.5 1 2 0.3", {"Body 1: radius must be 0 or more"}},
          {"rigid_static 0.5 1 1e200 0.3", {"Body 1: position is too far out"}},
          // A flat box is accepted in 2D, so its 0 is not given as a reason.
          {"rigid_box 0 0 0.5 1 2 0.3 0 0 0", {"Body 1: mass must be above 0"}},
          {"rigid_box 2 0 1e-200 1 2 0.3 0 0 0", {"Body 1: half-widths must be above 0"}},
          {"rigid_box 2 0.5 -1 1 2 0.3 0 0 0", {"Body 1: half-widths must be above 0"}},
          // The mass alone, and not the moment of inertia it gives.
          {"rigid_box -2 0.5 1 1 2 0.3 0 0 0", {"Body 1: mass must be above 0"}},
          {"rigid_box 2 1e-200 1e-200 1 2 0.3 0 0 0",
           {"Body 1: size and mass are out of the range a number can hold"}}}},
        {"type rigid3d\nrigid_body3d 1 1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n",
         {{"rigid_body3d 0 1 1 1 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0", {"Body 1: mass must be above 0"}},
          {"rigid_body3d 2 1 1 0 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: moments of inertia must be above 0"}},
          {"rigid_body3d 2 -1 0 1 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: moments of inertia must be above 0"}},
          {"rigid_body3d 2 1 3 1 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0", {"Body 1: " + not_solid}},
          {"rigid_body3d 2 1 1 1 -0.5 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: radius must be 0 or more"}},
          {"rigid_body3d 2 1 1 1 0.5 1e200 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: position is too far out"}},
          {"rigid_body3d 2 1 1 1 0.5 1 2 3 0 0 1 0 0 1e200 0 0 0 0",
           {"Body 1: velocity is too large"}},
          {"rigid_body3d 2 1 1 1 0.5 1 2 3 0 0 1 0 0 0 0 0 0 1e200",
           {"Body 1: angular velocity is too large"}},
          {"rigid_body3d 1e300 1 1 1 0.5 1 2 3 0 0 1 0 1e10 0 0 0 0 0",
           {"Body 1: mass times velocity is too large for a number to hold"}},
          {"rigid_body3d 2 1e300 1e300 1e300 0.5 1 2 3 0 0 1 0 1 0 0 0 1e10 0",
           {"Body 1: moments of inertia times angular velocity are too large for a number to "
            "hold"}},
          {"rigid_box3d 0 0.5 0 1 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: mass must be above 0", "Body 1: half-widths must be above 0"}},
          {"rigid_box3d 2 0.5 0 1 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: half-widths must be above 0"}},
          {"rigid_box3d 2 0.5 1 -1 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: half-widths must be above 0"}},
          {"rigid_box3d -2 0.5 1 1 1 2 3 0 0 1 0 0 0 0 0 0 0", {"Body 1: mass must be above 0"}},
          {"rigid_box3d 2 1e200 1 1 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: size and mass are out of the range a number can hold"}},
          // The moments of a shape are typed, so they are what to mend, and not its box.
          {"rigid_shape3d 0 1 1 1 0.5 0.5 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: mass must be above 0"}},
          {"rigid_shape3d 2 1 1 0 0.5 0.5 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: moments of inertia must be above 0"}},
          {"rigid_shape3d 2 1 3 1 0.5 0.5 0.5 1 2 3 0 0 1 0 0 0 0 0 0 0",
           {"Body 1: " + not_solid}},
          {"gravity3 0 0 1e200", {"gravity is too large"}},
          {"force 1e200 0 0", {"force is too large"}},
          {"torque 0 1e200 0", {"torque is too large"}},
          {"plane3 0 0 1 0\nplane3 1e-161 0 0 2", {"Plane 1: normal must be one unit long"}}}},
        {"type charges\ncharge 1 1 0 0 0 0\n",
         {{"charge 0 -2 1 2 3 4", {"Charge 1: mass must be above 0"}},
          {"charge 2 -2 1e200 2 3 4", {"Charge 1: position is too far out"}},
          {"charge 2 -2 1 2 1e200 4", {"Charge 1: velocity is too large"}},
          {"coulomb -1", {"coulomb constant must be 0 or more"}}}},
        {"type charges3d\ncharge3 1 1 0 0 0 0 0 0\n",
         {{"charge3 0 -2 1 2 3 4 5 6", {"Charge 1: mass must be above 0"}},
          {"charge3 2 -2 1 1e200 3 4 5 6", {"Charge 1: position is too far out"}},
          {"charge3 2 -2 1 2 3 4 1e200 6", {"Charge 1: velocity is too large"}},
          {"coulomb -1", {"coulomb constant must be 0 or more"}},
          {"efield3 0 1e200 0", {"electric field is too large"}},
          {"bfield3 1e200 0 0", {"magnetic field is too large"}}}},
        {"type springs\nspring_body 1 0 0 0 0\nspring_body 2 1 0 0 0\n",
         {{"spring_body 0 1 2 3 4", {"Node 2: mass must be above 0"}},
          {"spring_body 2 1 1e200 3 4", {"Node 2: position is too far out"}},
          {"spring_body 2 1 2 3 1e200", {"Node 2: velocity is too large"}}}},
        {"type springs3d\nspring_body3 1 0 0 0 0 0 0\nspring_body3 2 1 0 0 0 0 0\n",
         {{"spring_body3 0 1 2 3 4 5 6", {"Node 2: mass must be above 0"}},
          {"spring_body3 2 1 2 1e200 4 5 6", {"Node 2: position is too far out"}},
          {"spring_body3 2 1 2 3 4 5 1e200", {"Node 2: velocity is too large"}}}},
    };
    const auto more = [&](std::size_t type, const std::vector<Case>& cases) {
        types[type].cases.insert(types[type].cases.end(), cases.begin(), cases.end());
    };
    more(0, gravity);
    more(1, gravity);
    more(2, contact);
    more(3, contact);
    more(4, contact);
    more(5, contact);
    more(6, softened);
    more(7, softened);
    // The springs, in both dimensions alike. Spring 0 is a good one.
    for (const std::size_t type : {std::size_t{8}, std::size_t{9}})
    {
        const std::string first = "spring 0 1 1 10 0\n";
        more(type,
             {{first + "spring 1 1 1 10 0", {"Spring 1: both ends are node 1"}},
              {first + "spring 0 7 1 10 0", {"Spring 1: there is no node 7"}},
              {first + "spring 9 7 1 10 0", {"Spring 1: there is no node 9"}},
              {first + "spring 0 1 -1 10 0", {"Spring 1: rest length must be 0 or more"}},
              {first + "spring 0 1 1 -10 0", {"Spring 1: stiffness must be 0 or more"}},
              {first + "spring 0 1 1 10 -1", {"Spring 1: damping must be 0 or more"}},
              {first + "spring 0 1 1 1e9 0", {"Spring 1: " + stiff}},
              {first + "spring 0 1 1 0 1e9", {"Spring 1: " + stiff}},
              // All of them, in order, and then not what they are together.
              {first + "spring 1 1 1 10 0\nspring 0 1 -1 -10 -1\nspring 0 1 1 1e9 0",
               {"Spring 1: both ends are node 1", "Spring 2: rest length must be 0 or more",
                "Spring 2: stiffness must be 0 or more", "Spring 2: damping must be 0 or more",
                "Spring 3: " + stiff}},
              // dt^2 k (1/1 + 1/2) is 2.7 for each of these: under the limit of 4
              // alone, and over it together.
              {"spring 0 1 1 1.8e6 0\nspring 1 0 1 1.8e6 0", {stiff_together}}});
    }

    for (const Type& type : types)
    {
        const Scenario good = parsed(type.good);
        MALLOY_CHECK_TRUE(validate(good) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(problems(good).empty());
        for (const Case& c : type.cases)
        {
            MALLOY_CHECK_TRUE(
                refused(parsed(type.good + c.line + "\n"), c.reasons, type.good + c.line));
        }
        MALLOY_CHECK_TRUE(refused(parsed(type.good + "dt 0\n"), {"dt must be above 0"}, "dt 0"));
        MALLOY_CHECK_TRUE(refused(parsed(type.good + "dt -1\n"), {"dt must be above 0"}, "dt -1"));
    }

    // Nodes whose distance no number can hold the square of, though each is in
    // range, and two so light that their common mass is 0.
    MALLOY_CHECK_TRUE(refused(parsed("type springs3d\nspring_body3 1 1e154 0 0 0 0 0\n"
                                     "spring_body3 1 -1e154 0 0 0 0 0\nspring 0 1 1 1 0\n"),
                              {"Spring 0: its nodes are too far apart or too light"},
                              "far apart"));
    Scenario light;
    light.type = ScenarioType::Springs;
    light.spring_bodies.resize(2);
    light.spring_bodies[0].mass = light.spring_bodies[1].mass = 1e-320;
    light.spring_network.add({});
    MALLOY_CHECK_TRUE(
        refused(light, {"Spring 0: its nodes are too far apart or too light"}, "light"));

    // Everything at once: the settings, then the bodies, then the planes.
    MALLOY_CHECK_TRUE(refused(
        parsed("type rigid3d\nplane3 1e-161 0 0 2\nrigid_box3d 1 0 -1 1 0 0 0 0 0 1 0 0 0 0 0 0 0\n"
               "rigid_body3d 0 1 1 1 -1 0 0 0 0 0 1 0 0 0 0 0 0 0\nfriction -1\ndt 0\n"
               "restitution 2\n"),
        {"dt must be above 0", "restitution must be from 0 to 1", "friction must be 0 or more",
         "Body 0: half-widths must be above 0", "Body 1: mass must be above 0",
         "Body 1: radius must be 0 or more", "Plane 0: normal must be one unit long"},
        "everything"));
    // A refused spring waits for its nodes and the timestep.
    MALLOY_CHECK_TRUE(refused(parsed("type springs\nspring_body 1 0 0 0 0\nspring 0 0 1 1 0\n"
                                     "spring_body 0 0 0 0 0\n"),
                              {"Node 1: mass must be above 0"}, "a node before a spring"));

    // No more than 100, whatever kind of object they are about.
    std::string many = "type nbody3d\n";
    for (int i = 0; i < 150; ++i)
    {
        many += "body3 -1 0 0 1e200 0 0 0\n";
    }
    const std::vector<Problem> capped = problems(parsed(many));
    MALLOY_CHECK_EQ(capped.size(), std::size_t{100});
    MALLOY_CHECK_TRUE(capped.back().entity == (Entity{EntityKind::Body, 49}));
    many = "type springs\nspring_body 1 0 0 0 0\n";
    for (int i = 0; i < 150; ++i)
    {
        many += "spring 0 0 1 1 1\n";
    }
    MALLOY_CHECK_EQ(problems(parsed(many)).size(), std::size_t{100});
    return 0;
}

// The values no file can hold: a number that is not one, and an orientation that
// is not a unit quaternion.
int test_refused_in_memory()
{
    struct Case
    {
        ScenarioType type;
        std::function<void(Scenario&)> spoil;
        std::string reason;
    };
    const Vec3 endless{0.0, inf, 0.0};
    const std::vector<Case> cases{
        {ScenarioType::NBody, [](Scenario& s) { s.simulation.dt = inf; }, "dt must be above 0"},
        {ScenarioType::NBody, [](Scenario& s) { s.nbody_settings.g = nan; },
         "g must be 0 or more"},
        {ScenarioType::NBody, [](Scenario& s) { s.bodies[0].mass = inf; },
         "Body 0: mass must be above 0"},
        {ScenarioType::Particles, [](Scenario& s) { s.particle_settings.gravity.x = nan; },
         "gravity is too large"},
        {ScenarioType::Particles3D, [&](Scenario& s) { s.particle3d_settings.gravity = endless; },
         "gravity is too large"},
        {ScenarioType::Particles3D,
         [](Scenario& s) { s.particle3d_settings.wall_temperature.max_z = nan; },
         "wall temperatures must be 0 or more"},
        {ScenarioType::Rigid, [](Scenario& s) { s.rigid_settings.gravity.y = inf; },
         "gravity is too large"},
        {ScenarioType::Rigid, [](Scenario& s) { s.rigid_bodies[1].angle = nan; },
         "Body 1: angle must be a finite number"},
        {ScenarioType::Rigid, [](Scenario& s) { s.rigid_bodies[1].angular_velocity = inf; },
         "Body 1: angular velocity must be a finite number"},
        {ScenarioType::Rigid, [](Scenario& s) { s.rigid_bodies[1].half_extents = {inf, 1.0}; },
         "Body 1: half-widths must be finite numbers"},
        {ScenarioType::Rigid, [](Scenario& s) { s.rigid_settings.ground[0].normal.x = 3.0; },
         "Plane 0: normal must be one unit long"},
        {ScenarioType::Rigid, [](Scenario& s) { s.rigid_settings.ground[0].offset = nan; },
         "Plane 0: offset must be a finite number"},
        {ScenarioType::Rigid3D, [](Scenario& s) { s.rigid3d_settings.ground[0].offset = inf; },
         "Plane 0: offset must be a finite number"},
        {ScenarioType::Rigid3D,
         [](Scenario& s) { s.rigid_bodies3d[1].half_extents = {1.0, inf, 1.0}; },
         "Body 1: half-widths must be finite numbers"},
        {ScenarioType::Rigid3D, [](Scenario& s) { s.rigid_bodies3d[1].orientation.w = 2.0; },
         "Body 1: rotation is not a rotation"},
        {ScenarioType::Charges, [](Scenario& s) { s.charge_settings.k = inf; },
         "coulomb constant must be 0 or more"},
        {ScenarioType::Charges, [](Scenario& s) { s.charge_settings.electric.x = inf; },
         "electric field is too large"},
        {ScenarioType::Charges, [](Scenario& s) { s.charge_settings.magnetic = nan; },
         "magnetic field is too large"},
        {ScenarioType::Charges, [](Scenario& s) { s.charge_list[1].charge = nan; },
         "Charge 1: charge must be a finite number"},
        {ScenarioType::Charges3D, [](Scenario& s) { s.charge3d_settings.k = nan; },
         "coulomb constant must be 0 or more"},
        {ScenarioType::Charges3D, [](Scenario& s) { s.charge_list3d[1].charge = inf; },
         "Charge 1: charge must be a finite number"},
    };
    for (const Case& c : cases)
    {
        Scenario s;
        s.type = c.type;
        s.bodies.resize(2);
        s.particle_list.resize(2);
        s.particle_list3d.resize(2);
        s.rigid_bodies.resize(2);
        s.rigid_bodies3d.resize(2);
        s.charge_list.resize(2);
        s.charge_list3d.resize(2);
        s.rigid_settings.ground = {{Vec2{0.0, 1.0}, 0.5}};
        s.rigid3d_settings.ground = {{Vec3{0.0, 0.0, 1.0}, 0.5}};
        MALLOY_CHECK_TRUE(validate(s) == StepStatus::Ok);
        c.spoil(s);
        MALLOY_CHECK_TRUE(refused(s, {c.reason}, c.reason));
    }
    return 0;
}

// problems() puts one value at a time into an object made by default, which
// explains that value only as long as every default is itself valid.
int test_defaults_are_valid()
{
    const auto valid = [](const auto&... each) { return (each.is_valid() && ...); };
    MALLOY_CHECK_TRUE(valid(malloy::nbody::Body2D{}, malloy::nbody::Body3D{},
                            malloy::nbody::NBodySettings{}));
    MALLOY_CHECK_TRUE(valid(malloy::particles::Particle2D{}, malloy::particles::Particle3D{},
                            malloy::particles::ParticleSettings{},
                            malloy::particles::ParticleSettings3D{}));
    MALLOY_CHECK_TRUE(valid(malloy::rigid::RigidBody2D{}, malloy::rigid::RigidBody3D{},
                            malloy::rigid::RigidSettings{}, malloy::rigid::Rigid3DSettings{}));
    MALLOY_CHECK_TRUE(valid(malloy::springs::SpringBody2D{}, malloy::springs::SpringBody3D{},
                            malloy::springs::Spring{}));
    MALLOY_CHECK_TRUE(valid(malloy::charges::ChargedParticle2D{},
                            malloy::charges::ChargedParticle3D{},
                            malloy::charges::ChargeSettings{},
                            malloy::charges::Charge3DSettings{}));
    return 0;
}

// Bad values in random places of random scenarios. Whatever the world refuses has
// an explanation, and what it accepts has none.
int test_random_bad_values()
{
    const Real bad[] = {0.0,    -0.0,   -1.0,  -1e-300, 1e200, -1e200, 1e308, -1e308,
                        1e-320, 1e-200, 1e154, 3.0,     1e9,   inf,    -inf,  nan};
    const std::size_t from_a_file = 13; // the ones before the infinities
    Random random{20270101};
    std::size_t refusals = 0;
    for (const ScenarioType type : all_types)
    {
        std::size_t refusals_here = 0;
        for (int round = 0; round < 1500; ++round)
        {
            Scenario s = random_scenario(type, random);
            std::size_t numbers = 0;
            scenario_numbers::each_number(s, [&](Real&, scenario_numbers::Kind) { ++numbers; });
            const std::size_t allowed = random.chance(2) ? from_a_file : std::size(bad);
            for (std::size_t n = random.below(4); n > 0; --n)
            {
                const std::size_t target = random.below(numbers);
                const Real value = bad[random.below(allowed)];
                std::size_t at = 0;
                scenario_numbers::each_number(s, [&](Real& v, scenario_numbers::Kind) {
                    v = at++ == target ? value : v;
                });
            }
            if (random.chance(2)) // as a file would have it
            {
                scenario_test_tools::compute_box_inertias(s);
            }
            if (type == ScenarioType::Springs && random.chance(4))
            {
                s.spring_network.add({random.below(4), random.below(12), 1.0, 1.0, 1.0});
            }

            const StepStatus status = validate(s);
            const std::vector<Problem> list = problems(s);
            MALLOY_CHECK_EQ(list.empty(), status == StepStatus::Ok);
            refusals_here += list.empty() ? 0 : 1;
            for (const Problem& problem : list)
            {
                if (problem.reason == status_text(status))
                {
                    std::cerr << type_name(type) << ", round " << round
                              << ": refused without an explanation\n";
                    return 1;
                }
                // Every object named is there.
                if (problem.entity && is_3d(type))
                {
                    MALLOY_CHECK_TRUE(problem.entity->index < count(s, problem.entity->kind));
                }
            }
        }
        MALLOY_CHECK_TRUE(refusals_here > 100 && refusals_here < 1400);
        refusals += refusals_here;
    }
    MALLOY_CHECK_TRUE(refusals > 5000);
    return 0;
}

// --- Warnings ---

bool warned(const std::string& text, const Reasons& expected)
{
    const Scenario s = parsed(text);
    return validate(s) == StepStatus::Ok &&
           same(described(s.type, warnings(s)), expected, text);
}

int test_warnings()
{
    const std::string rigid = "type rigid3d\n";
    const auto box = [](const std::string& place, const std::string& turn = "0 0 1 0") {
        return "rigid_box3d 1 0.5 0.25 1 " + place + " " + turn + " 0 0 0 0 0 0\n";
    };
    const auto ball = [](const std::string& place) {
        return "rigid_body3d 1 1 1 1 0.5 " + place + " 0 0 1 0 0 0 0 0 0 0\n";
    };
    const Reasons inside{"Body 1: starts inside Body 0"};

    // Two boxes along each axis: touching, apart, and a little inside.
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("1 0 0"), {}));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0 0.5 0"), {}));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0 0 -2"), {}));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0.99 0 0"), inside));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0 -0.49 0"), inside));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0 0 1.99"), inside));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0 0 0"), inside));
    // A quarter turn about z gives the second the other width along x.
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0.76 0 0", "0 0 1 1.5707963267948966"),
                             {}));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0.74 0 0", "0 0 1 1.5707963267948966"),
                             inside));
    // A depth of a millionth of the size is the contact solver's own slop.
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0.9999995 0 0"), {}));
    MALLOY_CHECK_TRUE(warned(rigid + box("0 0 0") + box("0.999998 0 0"), inside));

    // A box and a sphere, whichever comes first, and two spheres.
    for (const bool box_first : {true, false})
    {
        const auto pair = [&](const std::string& place) {
            return rigid + (box_first ? box("0 0 0") + ball(place) : ball(place) + box("0 0 0"));
        };
        MALLOY_CHECK_TRUE(warned(pair("1 0 0"), {}));
        MALLOY_CHECK_TRUE(warned(pair("0.9 0 0"), inside));
        MALLOY_CHECK_TRUE(warned(pair("0 0.8 0"), {}));
        MALLOY_CHECK_TRUE(warned(pair("0 0.7 0"), inside));
    }
    MALLOY_CHECK_TRUE(warned(rigid + ball("0 0 0") + ball("0 1 0"), {}));
    MALLOY_CHECK_TRUE(warned(rigid + ball("0 0 0") + ball("0.97 0 0"), inside));
    MALLOY_CHECK_TRUE(warned(rigid + ball("0 0 0") + ball("0 0.6 0.7"), inside));
    MALLOY_CHECK_TRUE(warned(rigid + ball("0 0 0") + ball("0.8 0.8 0"), {}));
    // A body without a size collides with nothing, a plane included.
    const std::string bare = "rigid_body3d 1 1 1 1 0 0 0 0 0 0 1 0 0 0 0 0 0 0\n";
    MALLOY_CHECK_TRUE(warned(rigid + "plane3 0 0 1 5\n" + bare + bare, {}));
    // Each pair is given once, by its later body, and a third that is clear of
    // both is not.
    MALLOY_CHECK_TRUE(warned(rigid + ball("0.5 0 0") + ball("9 0 0") + ball("0 0 0") +
                                 ball("-0.5 0 0"),
                             {"Body 3: starts inside Body 2", "Body 2: starts inside Body 0"}));

    // A plane: resting on it, and below it by a box's own corner.
    const std::string floor = rigid + "plane3 0 0 1 -5\nplane3 0 0 2 1\n";
    MALLOY_CHECK_TRUE(warned(floor + box("0 0 2"), {}));
    MALLOY_CHECK_TRUE(warned(floor + ball("0 0 1.5"), {}));
    MALLOY_CHECK_TRUE(warned(floor + box("0 0 1.9"), {"Body 0: starts below Plane 1"}));
    MALLOY_CHECK_TRUE(warned(floor + ball("0 0 1.4"), {"Body 0: starts below Plane 1"}));
    MALLOY_CHECK_TRUE(warned(floor + ball("0 0 -20"), {"Body 0: starts below Plane 0",
                                                       "Body 0: starts below Plane 1"}));
    // Turned 0.5 about y, the lowest corner is 0.5 sin 0.5 + cos 0.5 = 1.11730
    // below the middle.
    MALLOY_CHECK_TRUE(warned(floor + box("0 0 2.1174", "0 1 0 0.5"), {}));
    MALLOY_CHECK_TRUE(warned(floor + box("0 0 2.1172", "0 1 0 0.5"),
                             {"Body 0: starts below Plane 1"}));

    // Particles and their walls.
    const std::string gas = "type particles3d\nbounds3 -1 -2 -3 1 2 3\n";
    const auto particle = [](const std::string& place, const std::string& radius = "0.25") {
        return "particle3 1 " + radius + " " + place + " 0 0 0\n";
    };
    MALLOY_CHECK_TRUE(warned(gas + particle("0 0 0") + particle("0.5 0 0"), {}));
    MALLOY_CHECK_TRUE(warned(gas + particle("0 0 0") + particle("0 0.4 0.2"),
                             {"Particle 1: starts inside Particle 0"}));
    MALLOY_CHECK_TRUE(warned(gas + particle("0 0 0") + particle("0.4 0.4 0"), {}));
    MALLOY_CHECK_TRUE(warned(gas + particle("0.75 -1.75 2.75"), {}));
    for (const char* place : {"0.8 0 0", "-0.8 0 0", "0 1.8 0", "0 -1.8 0", "0 0 2.8", "0 0 -2.8"})
    {
        MALLOY_CHECK_TRUE(warned(gas + particle(place), {"Particle 0: starts partly in a wall"}));
    }
    for (const char* place : {"1.1 0 0", "-1.1 0 0", "0 2.1 0", "0 -2.1 0", "0 0 3.1", "0 0 -3.1"})
    {
        MALLOY_CHECK_TRUE(warned(gas + particle(place), {"Particle 0: starts outside the walls"}));
        MALLOY_CHECK_TRUE(
            warned(gas + particle(place, "0"), {"Particle 0: starts outside the walls"}));
    }
    MALLOY_CHECK_TRUE(warned(gas + particle("1 0 0", "0") + particle("1 0 0", "0"), {}));

    // Points at one place: only exactly there, and each with the one before it.
    MALLOY_CHECK_TRUE(warned("type nbody3d\nbody3 1 1 2 3 0 0 0\nbody3 2 1 2 3.5 0 0 0\n"
                             "body3 3 1 2 3 0 0 0\nbody3 4 1 2 3 9 9 9\n",
                             {"Body 2: starts at the same point as Body 0",
                              "Body 3: starts at the same point as Body 2"}));
    MALLOY_CHECK_TRUE(warned("type charges3d\ncharge3 1 1 1 2 3 0 0 0\ncharge3 2 -1 1 2 3 0 0 0\n"
                             "charge3 2 -1 2 2 3 0 0 0\n",
                             {"Charge 1: starts at the same point as Charge 0"}));
    const std::string coincident = "its nodes start at the same point, so it pulls in no direction";
    MALLOY_CHECK_TRUE(warned("type springs3d\nspring_body3 1 1 2 3 0 0 0\n"
                             "spring_body3 1 4 2 3 0 0 0\nspring_body3 1 1 2 3 0 0 0\n"
                             "spring 0 1 1 1 0\nspring 2 0 1 1 0\n",
                             {"Spring 1: " + coincident}));

    // Nothing is said of a 2D scenario.
    MALLOY_CHECK_TRUE(warned("type nbody\nbody 1 0 0 0 0\nbody 1 0 0 0 0\n", {}));
    MALLOY_CHECK_TRUE(warned("type particles\nparticle 1 0.5 9 9 0 0\nparticle 1 0.5 9 9 0 0\n",
                             {}));

    // At most 100, for each kind of warning.
    std::string pile = rigid + "plane3 0 0 1 9\n";
    std::string heap = rigid;
    std::string cloud = "type nbody3d\n";
    std::string crowd = gas;
    std::string net = "type springs3d\nspring_body3 1 0 0 0 0 0 0\nspring_body3 1 0 0 0 0 0 0\n";
    for (int i = 0; i < 120; ++i)
    {
        pile += ball("0 0 0");
        heap += ball("0 0 0");
        cloud += "body3 1 0 0 0 0 0 0\n";
        crowd += particle("0 0 0");
        net += "spring 0 1 1 1 0\n";
    }
    for (const std::string& text : {pile, heap, cloud, crowd, net})
    {
        MALLOY_CHECK_EQ(warnings(parsed(text)).size(), std::size_t{100});
    }
    // Many at one place are still each given with the one before it in the file.
    const std::vector<Problem> chain = warnings(parsed(cloud));
    for (std::size_t i = 0; i < chain.size(); ++i)
    {
        MALLOY_CHECK_EQ(describe(ScenarioType::NBody3D, chain[i]),
                        "Body " + std::to_string(i + 1) + ": starts at the same point as Body " +
                            std::to_string(i));
    }
    return 0;
}

// The pairs that are looked at are the ones that touch: the same warnings as
// asking every pair, for bodies spread so that some touch.
int test_warnings_find_every_pair()
{
    Random random{71};
    for (int round = 0; round < 150; ++round)
    {
        Scenario s;
        s.type = ScenarioType::Particles3D;
        s.particle3d_settings.bounds = {Vec3{-9.0, -9.0, -9.0}, Vec3{9.0, 9.0, 9.0}};
        Scenario balls;
        balls.type = ScenarioType::Rigid3D;
        for (int i = 0; i < 40; ++i)
        {
            // Most spread out along each axis in turn.
            Vec3 place = random.vec3(2.5);
            (round % 3 == 0 ? place.x : round % 3 == 1 ? place.y : place.z) *= 2.0;
            const Real radius = random.between(0.0, 0.9);
            s.particle_list3d.push_back({place, Vec3{}, 1.0, radius});
            malloy::rigid::RigidBody3D ball;
            ball.position = place;
            ball.radius = radius;
            balls.rigid_bodies3d.push_back(ball);
        }
        std::size_t touching = 0;
        for (std::size_t i = 0; i < s.particle_list3d.size(); ++i)
        {
            for (std::size_t j = 0; j < i; ++j)
            {
                const auto& a = s.particle_list3d[i];
                const auto& b = s.particle_list3d[j];
                touching += malloy::math::distance(a.position, b.position) < a.radius + b.radius
                                ? 1
                                : 0;
            }
        }
        MALLOY_CHECK_TRUE(touching > 0 && touching < 100);
        MALLOY_CHECK_EQ(warnings(s).size(), touching);
        MALLOY_CHECK_EQ(warnings(balls).size(), touching);
    }
    return 0;
}

// A box turned any way is below a plane when its lowest corner is.
int test_lowest_corner()
{
    Random random{29};
    for (int i = 0; i < 200; ++i)
    {
        Scenario s;
        s.type = ScenarioType::Rigid3D;
        malloy::rigid::RigidBody3D box;
        box.position = random.vec3(3.0);
        box.half_extents = {random.between(0.2, 2.0), random.between(0.2, 2.0),
                            random.between(0.2, 2.0)};
        box.orientation =
            malloy::math::from_axis_angle(random.vec3(1.0), random.between(-3.0, 3.0));
        s.rigid_bodies3d = {box};
        const Vec3 direction = random.vec3(1.0);
        const Vec3 normal = direction / malloy::math::length(direction);
        Real lowest = inf;
        for (int corner = 0; corner < 8; ++corner)
        {
            const Vec3 own{(corner & 1) != 0 ? box.half_extents.x : -box.half_extents.x,
                           (corner & 2) != 0 ? box.half_extents.y : -box.half_extents.y,
                           (corner & 4) != 0 ? box.half_extents.z : -box.half_extents.z};
            lowest = std::min(
                lowest, malloy::math::dot(normal, box.position + malloy::math::rotate(
                                                                     box.orientation, own)));
        }
        s.rigid3d_settings.ground = {{normal, lowest - 1e-4}};
        MALLOY_CHECK_TRUE(warnings(s).empty());
        s.rigid3d_settings.ground[0].offset = lowest + 1e-4;
        MALLOY_CHECK_EQ(warnings(s).size(), std::size_t{1});
    }
    return 0;
}

int test_describe()
{
    const SourceLines lines{{3, 5, 8}, {9}, {2, 4}};
    const auto with_line = [&](const Problem& p) {
        return describe(ScenarioType::Springs3D, p, lines);
    };
    MALLOY_CHECK_EQ(with_line({Entity{EntityKind::Body, 2}, "why"}),
                    std::string{"line 8: Node 2: why"});
    MALLOY_CHECK_EQ(with_line({Entity{EntityKind::Spring, 0}, "why"}),
                    std::string{"line 9: Spring 0: why"});
    MALLOY_CHECK_EQ(with_line({Entity{EntityKind::Plane, 1}, "why"}),
                    std::string{"line 4: Plane 1: why"});
    // No line for the whole scenario, nor for an object the lines do not have.
    MALLOY_CHECK_EQ(with_line({std::nullopt, "why"}), std::string{"why"});
    MALLOY_CHECK_EQ(with_line({Entity{EntityKind::Spring, 1}, "why"}),
                    std::string{"Spring 1: why"});
    return 0;
}

// The line each object came from, comments, blank lines and lattices included.
int test_source_lines()
{
    const auto lines_of = [](const std::string& text) {
        std::istringstream in(text);
        return parse_scenario(in).lines;
    };
    using Lines = std::vector<std::size_t>;
    SourceLines lines = lines_of("type rigid3d\n\nrigid_box3d 1 1 1 1 0 0 0 0 0 1 0 0 0 0 0 0 0\n"
                                 "# a floor\nplane3 0 0 1 0\ndt 0.01\n"
                                 "rigid_body3d 1 1 1 1 1 9 0 0 0 0 1 0 0 0 0 0 0 0\n"
                                 "plane3 0 1 0 0\n");
    MALLOY_CHECK_TRUE(lines.bodies == (Lines{3, 7}));
    MALLOY_CHECK_TRUE(lines.planes == (Lines{5, 8}));
    MALLOY_CHECK_TRUE(lines.springs.empty());
    for (const bool three : {true, false})
    {
        const std::string z = three ? " 0 0" : "";
        const std::string node = (three ? "spring_body3 1 0 0 0 0" : "spring_body 1 0 0 0 0") + z;
        lines = lines_of(std::string{"type "} + (three ? "springs3d" : "springs") + "\n" + node +
                         "\nspring 0 1 1 1 0\n" + node + "\n\nspring 1 0 1 1 0\n");
        MALLOY_CHECK_TRUE(lines.bodies == (Lines{2, 4}));
        MALLOY_CHECK_TRUE(lines.springs == (Lines{3, 6}));
    }
    lines = lines_of("type rigid\nground 0 1 0\nrigid_static 1 0 0 0\n");
    MALLOY_CHECK_TRUE(lines.planes == Lines{2} && lines.bodies == Lines{3});
    // A lattice is laid out after the particles listed below it.
    lines = lines_of("type particles\nlattice 2 1 1 0.1 1\nparticle 1 0.1 0 0 0 0\n");
    MALLOY_CHECK_TRUE(lines.bodies == (Lines{3, 2, 2}));

    // The line an error names is given as a number too, and 0 when it names none.
    const auto refusal = [](const std::string& text) {
        std::istringstream in(text);
        return parse_scenario(in);
    };
    MALLOY_CHECK_EQ(refusal("dt 1\n\nbodi 1\n").error_line, std::size_t{3});
    ScenarioParseResult hex = refusal("g 1\nbody 1 0 0x1 0 0\n");
    MALLOY_CHECK_FALSE(hex.ok);
    MALLOY_CHECK_EQ(hex.error_line, std::size_t{2});
    MALLOY_CHECK_EQ(hex.error.rfind("line 2: ", 0), std::size_t{0});
    const std::string crowded = "type particles\nparticle 1 0 0 0 0 0\nlattice 2 9 1 0.5 1\n\n";
    MALLOY_CHECK_EQ(refusal(crowded).error_line, std::size_t{3});
    MALLOY_CHECK_EQ(refusal("steps 100000000\noutput_every 1\nbody 1 0 0 0 0\n").error_line,
                    std::size_t{0});
    return 0;
}
} // namespace

int problem_tests()
{
    return test_describe() != 0 || test_source_lines() != 0 || test_defaults_are_valid() != 0 ||
                   test_refused_files() != 0 || test_refused_in_memory() != 0 ||
                   test_random_bad_values() != 0 || test_warnings() != 0 ||
                   test_warnings_find_every_pair() != 0 || test_lowest_corner() != 0
               ? 1
               : 0;
}
