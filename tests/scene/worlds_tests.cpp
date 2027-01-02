#include <test_check.hpp>

#include <cmath>
#include <map>
#include <random>
#include <string>

#include <malloy/scenario/settings.hpp>

#include "scenes.hpp"

using namespace scene_tests;
using malloy::sim_core::StepStatus;

namespace
{
Worlds worlds_of(const Scene& scene) { return Worlds::make(scene).value(); }

double number(const Object& object, const char* field, std::size_t component = 0)
{
    return malloy::scenario::values_of(object, field)[component];
}

// Applies a change that must be refused, and checks that not one bit moved.
std::string refused(Worlds& worlds, const Change& change)
{
    const auto before = bits(worlds);
    const std::vector<Problem> found = worlds.apply(change);
    return found.empty()            ? "it was taken"
           : bits(worlds) != before ? "it changed something"
                                    : first(found);
}

int test_every_change()
{
    for (const ScenarioType type : types_3d)
    {
        const Scene scene = busy(type);
        Worlds w = worlds_of(scene);
        MALLOY_CHECK_TRUE(w.type() == type);
        for (int i = 0; i < 30; ++i)
        {
            MALLOY_CHECK_TRUE(w.step().ok());
        }

        // A field of an object, and nothing else of it: not one bit of the others.
        const Object before = *w.object(3);
        MALLOY_CHECK_TRUE(w.apply(Set{3, "mass", {4.5}}).empty());
        Object expected = before;
        malloy::scenario::values_of(expected, "mass")[0] = 4.5;
        MALLOY_CHECK_TRUE(*w.object(3) == expected);
        MALLOY_CHECK_TRUE(w.apply(Set{3, "px", {0.5, 0.7, 0.9}}).empty());
        MALLOY_CHECK_EQ(number(*w.object(3), "px", 1), 0.7);

        // One component at a time, and the others stay.
        for (std::size_t k = 0; k < 3; ++k)
        {
            std::vector<double> at{number(*w.object(3), "px", 0), number(*w.object(3), "px", 1),
                                   number(*w.object(3), "px", 2)};
            at[k] += 0.05;
            MALLOY_CHECK_TRUE(w.apply(Set{3, "px", at}).empty());
            for (std::size_t c = 0; c < 3; ++c)
            {
                MALLOY_CHECK_EQ(number(*w.object(3), "px", c), at[c]);
            }
        }

        // A new object goes to the end, under its own number.
        MALLOY_CHECK_TRUE(w.apply(Add{{20, "New", before}}).empty());
        MALLOY_CHECK_EQ(w.ids(EntityKind::Body).back(), Id{20});
        MALLOY_CHECK_TRUE(alike(*w.object(20), before));
        MALLOY_CHECK_EQ(w.at({EntityKind::Body, 3}), Id{20});
        MALLOY_CHECK_EQ(w.at({EntityKind::Body, 4}), no_id);

        // A push: p = m v.
        const double mass = number(before, "mass");
        MALLOY_CHECK_TRUE(w.apply(Push{20, {3.0 * mass, 0, 0}, {}}).empty());
        const Object pushed = *w.object(20);
        MALLOY_CHECK_NEAR(number(pushed, "vx") - number(before, "vx"), 3.0, 1e-12);

        // The first object goes, and every other keeps its number and its values.
        const Object second = *w.object(2);
        for (const Change& change : w.removal(1))
        {
            MALLOY_CHECK_TRUE(w.apply(change).empty());
        }
        MALLOY_CHECK_FALSE(w.has(1));
        MALLOY_CHECK_TRUE(w.at({EntityKind::Body, 0}) == 2 && *w.object(2) == second);
        MALLOY_CHECK_TRUE(*w.object(20) == pushed);
        MALLOY_CHECK_TRUE(w.step().ok());

        // What is refused, in words, with every bit left alone.
        MALLOY_CHECK_EQ(refused(w, Remove{1}), std::string{"Object 1: is not there"});
        MALLOY_CHECK_EQ(refused(w, Set{1, "mass", {1}}), std::string{"Object 1: is not there"});
        MALLOY_CHECK_EQ(refused(w, SetName{1, "x"}), std::string{"Object 1: is not there"});
        MALLOY_CHECK_EQ(refused(w, Push{1, {1, 0, 0}, {}}), std::string{"Object 1: is not there"});
        const std::string two = w.label(2);
        MALLOY_CHECK_EQ(refused(w, Set{2, "mass", {-1}}), two + ": mass must be above 0");
        MALLOY_CHECK_EQ(refused(w, Set{2, "mass", {std::nan("")}}),
                        two + ": every value must be a finite number");
        MALLOY_CHECK_EQ(refused(w, Set{2, "color", {}}), two + ": has no field called color");
        MALLOY_CHECK_EQ(refused(w, Set{2, "color", {1}}), two + ": has no field called color");
        MALLOY_CHECK_EQ(refused(w, Set{2, "px", {1}}), two + ": needs 3 values there, not 1");
        MALLOY_CHECK_EQ(w.apply(Set{2, "px", {1}}).front().field, std::string{"px"});
        MALLOY_CHECK_EQ(refused(w, SetName{2, "a\nb"}),
                        two + ": a name must be one line, without control characters");
        MALLOY_CHECK_EQ(refused(w, Push{2, {std::nan(""), 0, 0}, {}}),
                        two + ": cannot take that push: its speed would not be a usable number");
        MALLOY_CHECK_TRUE(refused(w, Push{2, {1e308, 1e308, 1e308}, {}}).starts_with(two));
        MALLOY_CHECK_EQ(refused(w, Add{{2, "Twin", before}}),
                        std::string{"Twin: needs a number of its own"});
        MALLOY_CHECK_EQ(refused(w, Add{{no_id, "", before}}),
                        malloy::scenario::kind_name(before.kind) +
                            std::string{" 0: needs a number of its own"});
        MALLOY_CHECK_FALSE(refused(w, Add{{max_id + 1, "", before}}) == "it was taken");
        Object bad = before;
        malloy::scenario::values_of(bad, "mass")[0] = 0.0;
        MALLOY_CHECK_EQ(refused(w, Add{{30, "Empty", bad}}),
                        std::string{"Empty: mass must be above 0"});
        MALLOY_CHECK_EQ(w.apply(Add{{30, "Empty", bad}}).front().id, Id{30});
        MALLOY_CHECK_EQ(w.apply(Add{{30, "Empty", bad}}).front().field, std::string{"mass"});
        malloy::scenario::values_of(bad, "mass")[0] = std::nan("");
        MALLOY_CHECK_EQ(refused(w, Add{{30, "Odd", bad}}),
                        std::string{"Odd: every value must be a finite number"});
        const Problem nameless = w.apply(Add{{30, "a\nb", before}}).front();
        MALLOY_CHECK_TRUE(nameless.id == 30 && nameless.field == "name" &&
                          nameless.who ==
                              malloy::scenario::kind_name(before.kind) + std::string{" 30"});
        MALLOY_CHECK_EQ(refused(w, Add{{w.science(), "", before}}),
                        malloy::scenario::kind_name(before.kind) +
                            (" " + std::to_string(w.science())) + ": needs a number of its own");
        MALLOY_CHECK_FALSE(refused(w, Add{{30, "", made(ObjectKind::Body, {})}}) == "it was taken");
        for (const char* const fixed : {"dt", "seed", "steps", "output_every"})
        {
            MALLOY_CHECK_EQ(refused(w, setting(w, fixed, {1})),
                            std::string{"cannot be changed while the scene runs"});
        }
        MALLOY_CHECK_EQ(w.apply(setting(w, "dt", {1})).front().field, std::string{"dt"});
        MALLOY_CHECK_EQ(w.apply(setting(w, "dt", {1})).front().id, w.science());
        MALLOY_CHECK_EQ(refused(w, SetSetting{2, "friction", {1}}),
                        two + ": is not a science of this scene");
        MALLOY_CHECK_EQ(w.apply(SetName{2, "a\nb"}).front().field, std::string{"name"});
        MALLOY_CHECK_TRUE(w.apply(SetName{w.science(), "Mine"}).empty());
        const Problem many = w.apply(Set{2, "mass", {1, 2}}).front();
        MALLOY_CHECK_TRUE(many.id == 2 && many.who == two && many.field == "mass");
        for (const Change& change : std::vector<Change>{
                 Set{2, "mass", {-1}}, Push{2, {std::nan(""), 0, 0}, {}}, SetName{77, "x"},
                 Set{77, "mass", {1}}, Remove{77}, Push{77, {}, {}}})
        {
            const Problem why = w.apply(change).front();
            MALLOY_CHECK_TRUE(why.id == subject(change) && why.who == w.label(subject(change)));
        }
        MALLOY_CHECK_EQ(refused(w, setting(w, "viscosity", {1})),
                        std::string{"there is no setting called viscosity"});
    }
    return 0;
}

int test_settings()
{
    struct Case
    {
        ScenarioType type;
        const char* name;
        std::vector<double> good;
        std::vector<double> bad;
    };
    for (const Case& c : {Case{ScenarioType::NBody3D, "g", {2.5}, {-1}},
                          Case{ScenarioType::NBody3D, "softening", {0.1}, {-1}},
                          Case{ScenarioType::Rigid3D, "gravity", {0, 1, -3}, {0, 0, 1e200}},
                          Case{ScenarioType::Rigid3D, "friction", {0.1}, {-0.1}},
                          Case{ScenarioType::Rigid3D, "restitution", {0.5}, {1.5}},
                          Case{ScenarioType::Particles3D, "restitution", {0.5}, {1.5}},
                          Case{ScenarioType::Particles3D,
                               "wall_temperature",
                               {1, 0, 0, 0, 0, 3},
                               {-1, 0, 0, 0, 0, 0}},
                          Case{ScenarioType::Charges3D, "coulomb", {2.5}, {-1}},
                          Case{ScenarioType::Charges3D, "coulomb", {0}, {std::nan("")}},
                          Case{ScenarioType::Charges3D, "bfield", {0, 0, 2}, {0, 1e200, 0}}})
    {
        Worlds w = worlds_of(busy(c.type));
        // Until a thermal wall has drawn random numbers, where there is one.
        for (int i = 0; i < 20 || (w.particles() != nullptr &&
                                   w.moment().particle3d_settings.seed == 7 && i < 5000);
             ++i)
        {
            w.step();
        }
        const std::uint64_t random = w.moment().particle3d_settings.seed;
        MALLOY_CHECK_TRUE(w.particles() == nullptr || random != 7);
        MALLOY_CHECK_TRUE(refused(w, setting(w, c.name, c.bad)).find("must be") !=
                          std::string::npos);
        MALLOY_CHECK_EQ(w.apply(setting(w, c.name, c.bad)).front().field, std::string{c.name});
        std::vector<double> short_of = c.good;
        short_of.push_back(1.0);
        MALLOY_CHECK_TRUE(refused(w, setting(w, c.name, short_of)).find(" values, not ") !=
                          std::string::npos);
        MALLOY_CHECK_EQ(w.apply(setting(w, c.name, short_of)).front().field, std::string{c.name});
        MALLOY_CHECK_TRUE(w.apply(setting(w, c.name, c.good)).empty());
        for (const malloy::scenario::Setting& row : malloy::scenario::settings(w.moment()))
        {
            for (std::size_t i = 0; row.name == c.name && i < c.good.size(); ++i)
            {
                MALLOY_CHECK_EQ(row.values[i].text, malloy::scenario::format_exact(c.good[i]));
            }
        }
        // The random numbers go on where they were.
        MALLOY_CHECK_EQ(w.moment().particle3d_settings.seed, random);
        MALLOY_CHECK_TRUE(w.step().ok());
    }

    // One setting after another: the second keeps the first.
    Worlds w = worlds_of(busy(ScenarioType::NBody3D));
    MALLOY_CHECK_TRUE(w.apply(setting(w, "g", {2.5})).empty() &&
                      w.apply(setting(w, "softening", {0.3})).empty());
    MALLOY_CHECK_TRUE(w.nbody()->nbody_settings().g == 2.5 &&
                      w.nbody()->nbody_settings().softening == 0.3);
    MALLOY_CHECK_TRUE(w.step().ok() && w.dt() == 0.005 && w.elapsed_time() == 0.005);
    return 0;
}

// Two changes are the same when everything about them is, and each says what it is about.
int test_changes_as_values()
{
    const Object body = made(ObjectKind::Body3, {});
    const Vec3 hit{1, 2, 3};
    const std::vector<Change> all{
        Add{{1, "", body}}, Add{{2, "", body}}, Add{{1, "x", body}}, Remove{1}, Remove{2},
        Set{1, "mass", {1}}, Set{2, "mass", {1}}, Set{1, "radius", {1}}, Set{1, "mass", {2}},
        SetName{1, "a"}, SetName{2, "a"}, SetName{1, "b"}, SetSetting{1, "g", {1}},
        SetSetting{2, "g", {1}}, SetSetting{1, "softening", {1}}, SetSetting{1, "g", {2}},
        Push{1, hit, {}}, Push{2, hit, {}}, Push{1, {0, 2, 3}, {}}, Push{1, {1, 0, 3}, {}},
        Push{1, {1, 2, 0}, {}}, Push{1, hit, hit}, Push{1, hit, Vec3{1, 2, 0}}};
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        for (std::size_t j = 0; j < all.size(); ++j)
        {
            MALLOY_CHECK_EQ(all[i] == all[j], i == j);
        }
        const bool of_two = i == 1 || i == 4 || i == 6 || i == 10 || i == 13 || i == 17;
        MALLOY_CHECK_EQ(subject(all[i]), Id{of_two ? 2U : 1U});
    }
    // By their places above: what the second of a pair makes pointless.
    const auto pair = [&](std::size_t a, std::size_t b) { return same_target(all[a], all[b]); };
    MALLOY_CHECK_TRUE(pair(5, 8) && pair(9, 11) && pair(12, 15));
    MALLOY_CHECK_FALSE(pair(5, 6) || pair(5, 7) || pair(9, 10) || pair(12, 13) || pair(12, 14));
    MALLOY_CHECK_FALSE(pair(5, 12) || pair(9, 5) || pair(16, 16) || pair(3, 3) || pair(0, 0));
    return 0;
}

// The axis and the angle of a turn go together, and come out the way they were asked for.
int test_turns_and_kinds()
{
    Worlds w = worlds_of(busy(ScenarioType::Rigid3D));
    const auto& body = [&]() -> const malloy::rigid::RigidBody3D&
    { return w.rigid()->bodies()[0]; };
    for (const Set& half : {Set{2, "axisx", {1, 0, 0}}, Set{2, "angle", {0.1}}})
    {
        MALLOY_CHECK_EQ(refused(w, half),
                        std::string{"Box 2: is turned by its axis and its angle together, as "
                                    "\"turn\""});
    }
    MALLOY_CHECK_TRUE(w.apply(Set{2, "turn", {2, 0, 0, 0.7}}).empty());
    MALLOY_CHECK_NEAR(body().orientation.w, std::cos(0.35), 1e-15);
    MALLOY_CHECK_NEAR(body().orientation.v.x, std::sin(0.35), 1e-15);
    for (const double angle : {0.1, -0.1, -0.2, -0.3, 0.0, 0.4, 3.0})
    {
        MALLOY_CHECK_TRUE(w.apply(Set{2, "turn", {1, 0, 0, angle}}).empty());
        const auto& q = body().orientation;
        MALLOY_CHECK_NEAR(2.0 * std::atan2(q.v.x, q.w), angle, 1e-15);
        MALLOY_CHECK_TRUE(w.step().ok());
    }
    MALLOY_CHECK_TRUE(w.apply(Set{2, "turn", {0, 1, 0, 1.0}}).empty());
    MALLOY_CHECK_NEAR(body().orientation.v.y, std::sin(0.5), 1e-15);
    MALLOY_CHECK_TRUE(refused(w, Set{2, "turn", {0, 1, 0}}).find("needs 4 values") !=
                      std::string::npos);
    MALLOY_CHECK_EQ(w.apply(Set{2, "turn", {0, 1, 0, std::nan("")}}).front().field,
                    std::string{"turn"});
    Worlds point = worlds_of(busy(ScenarioType::NBody3D));
    MALLOY_CHECK_EQ(refused(point, Set{2, "turn", {0, 1, 0, 1}}),
                    std::string{"Body 2: has no field called turn"});

    // A reason about a value that is worked out is said at the field that was set.
    for (const Set& set : {Set{2, "hx", {0, 0, 0}}, Set{2, "hx", {-1, 1, 1}},
                           Set{4, "radius", {1e160}}, Set{4, "radius", {-1}}})
    {
        MALLOY_CHECK_FALSE(refused(w, set) == "it was taken");
        MALLOY_CHECK_EQ(w.apply(set).front().field, set.field);
        MALLOY_CHECK_EQ(w.apply(set).front().id, set.id);
    }
    MALLOY_CHECK_TRUE(w.apply(Set{1, "nx", {1, 0, 0}}).empty());
    MALLOY_CHECK_EQ(w.rigid()->settings().ground[0].normal.x, 1.0);

    // A body whose moments of inertia were typed stays one, also when they come to be
    // those of a ball, and a later change does not work them out.
    const Object typed =
        made(ObjectKind::RigidBody3,
             {{"mass", {1}}, {"Ix", {1, 1, 1}}, {"radius", {1}}, {"px", {9, 9, 9}}});
    MALLOY_CHECK_TRUE(w.apply(Add{{20, "", typed}}).empty());
    MALLOY_CHECK_TRUE(w.apply(Set{20, "mass", {2.5}}).empty());
    MALLOY_CHECK_EQ(w.rigid()->bodies().back().inertia.x, malloy::scenario::ball_inertia(2.5, 1.0));
    MALLOY_CHECK_TRUE(w.object(20)->kind == ObjectKind::RigidBody3 &&
                      number(*w.object(20), "Ix", 2) == 1.0);
    MALLOY_CHECK_TRUE(w.things().at(3).object == *w.object(20) && w.things().at(3).id == 20);
    MALLOY_CHECK_TRUE(w.apply(Remove{2}).empty());
    MALLOY_CHECK_TRUE(w.object(4)->kind == ObjectKind::Sphere3 &&
                      w.object(20)->kind == ObjectKind::RigidBody3);
    MALLOY_CHECK_TRUE(w.apply(Set{20, "mass", {5}}).empty());
    MALLOY_CHECK_TRUE(w.rigid()->bodies().back().inertia.y == 1.0 &&
                      number(*w.object(20), "radius") == 1.0);
    return 0;
}

// What belongs to one science only.
int test_springs_planes_and_shapes()
{
    Worlds w = worlds_of(busy(ScenarioType::Springs3D));
    MALLOY_CHECK_EQ(refused(w, Remove{2}), std::string{"Node 2: is still held by a spring"});
    MALLOY_CHECK_TRUE(w.removal(2) == (std::vector<Change>{Remove{4}, Remove{5}, Remove{2}}));
    MALLOY_CHECK_TRUE(w.removal(5) == (std::vector<Change>{Remove{5}}) && w.removal(77).empty());
    MALLOY_CHECK_EQ(refused(w, Push{4, {1, 0, 0}, {}}), std::string{"Spring 4: cannot be pushed"});
    MALLOY_CHECK_TRUE(refused(w, Push{1, {1, 0, 0}, Vec3{}}).find("only be pushed at its center") !=
                      std::string::npos);
    MALLOY_CHECK_TRUE(w.apply(Push{1, {1, 0, 0}, Vec3{}}).front().id == 1 &&
                      w.apply(Remove{2}).front().id == 2);
    MALLOY_CHECK_TRUE(w.object(5)->values[0] == 2.0 && w.object(5)->values[1] == 3.0);
    // The ends are numbers of objects, also after the places have moved.
    for (const Change& change : w.removal(1))
    {
        MALLOY_CHECK_TRUE(w.apply(change).empty());
    }
    MALLOY_CHECK_TRUE(w.object(5)->values[0] == 2.0 && w.object(5)->values[1] == 3.0);
    MALLOY_CHECK_TRUE(w.apply(Set{5, "stiffness", {33.0}}).empty());
    MALLOY_CHECK_TRUE(
        w.apply(Add{{9, "Third", made(ObjectKind::SpringNode3, {{"px", {5, 0, 0}}})}}).empty());
    MALLOY_CHECK_TRUE(w.apply(Set{5, "b", {9.0}}).empty());
    MALLOY_CHECK_TRUE(w.object(5)->values[0] == 2.0 && w.object(5)->values[1] == 9.0);
    MALLOY_CHECK_EQ(w.springs()->network().springs()[0].b, std::size_t{2});
    MALLOY_CHECK_EQ(w.springs()->network().springs()[0].stiffness, 33.0);
    for (const double end : {1.0, 5.0, 2.5, -1.0})
    {
        MALLOY_CHECK_EQ(refused(w, Set{5, "b", {end}}),
                        std::string{"Spring 5: joins an object that is not there"});
    }
    MALLOY_CHECK_EQ(refused(w, Set{5, "b", {2.0}}),
                    std::string{"Spring 5: joins an object to itself"});
    const Object loose = made(ObjectKind::Spring, {{"a", {2}}, {"b", {77}}});
    MALLOY_CHECK_TRUE(refused(w, Add{{30, "Rope", loose}}).starts_with("Rope: "));
    MALLOY_CHECK_EQ(w.apply(Add{{30, "", made(ObjectKind::Body3, {})}}).front().id, Id{30});
    MALLOY_CHECK_TRUE(w.apply(Set{5, "a", {3.0}}).empty() && w.object(5)->values[0] == 3.0);
    MALLOY_CHECK_TRUE(w.apply(Set{5, "a", {2.0}}).empty());
    MALLOY_CHECK_FALSE(refused(w, Set{5, "stiffness", {1e12}}) ==
                       "it was taken"); // too stiff to step
    MALLOY_CHECK_TRUE(
        w.apply(Add{{10, "",
                     made(ObjectKind::Spring,
                          {{"a", {9}}, {"b", {3}}, {"rest_length", {1}}, {"stiffness", {1}}})}})
            .empty());
    MALLOY_CHECK_TRUE(refused(w, Add{{11, "", made(ObjectKind::Spring, {{"a", {9}}, {"b", {11}}})}})
                          .find("joins") != std::string::npos);
    const Names names{{2, "Second"}, {9, "Third"}};
    const auto ends = [&](const Names& known) {
        std::string out;
        for (const malloy::scenario::Quantity& row : w.inspect(5, known))
        {
            out += row.label == "Endpoints" ? row.text : "";
        }
        return out;
    };
    MALLOY_CHECK_EQ(ends(names), std::string{"Second, Third"});
    MALLOY_CHECK_EQ(ends({}), std::string{"Node 2, Node 9"});
    MALLOY_CHECK_TRUE(w.inspect(77).empty());
    // An Id that is also a place in the list is still an Id.
    Worlds fresh = worlds_of(busy(ScenarioType::Springs3D));
    MALLOY_CHECK_TRUE(fresh.apply(Set{4, "b", {3}}).empty() && fresh.object(4)->values[1] == 3.0);

    // Planes are objects too, and a ball's moments of inertia follow its size.
    Worlds r = worlds_of(busy(ScenarioType::Rigid3D));
    for (int i = 0; i < 100; ++i)
    {
        r.step();
    }
    const Id floor = r.ids(EntityKind::Plane).front();
    MALLOY_CHECK_TRUE(
        r.apply(Add{{50, "Wall", made(ObjectKind::Plane3, {{"nx", {-1, 0, 0}}, {"offset", {-9}}})}})
            .empty());
    MALLOY_CHECK_TRUE(r.apply(Set{50, "offset", {-8}}).empty());
    MALLOY_CHECK_EQ(r.rigid()->settings().ground[1].offset, -8.0);
    MALLOY_CHECK_FALSE(refused(r, Set{50, "nx", {0, 0, 0}}) == "it was taken");
    MALLOY_CHECK_TRUE(r.apply(Remove{floor}).empty());
    MALLOY_CHECK_TRUE(r.at({EntityKind::Plane, 0}) == 50 &&
                      r.rigid()->settings().ground.size() == 1);
    MALLOY_CHECK_EQ(refused(r, Push{50, {1, 0, 0}, {}}),
                    std::string{"Ground plane 50: cannot be pushed"});
    const Id ball = 4;
    MALLOY_CHECK_TRUE(r.object(ball)->kind == ObjectKind::Sphere3);
    MALLOY_CHECK_TRUE(r.apply(Set{ball, "radius", {0.6}}).empty());
    MALLOY_CHECK_TRUE(r.object(ball)->kind == ObjectKind::Sphere3);
    MALLOY_CHECK_EQ(r.rigid()->bodies()[2].inertia.y, malloy::scenario::ball_inertia(1.0, 0.6));
    // A push off the center turns a body, one at the center does not.
    const Vec3 spin = r.rigid()->bodies()[2].angular_velocity;
    const Vec3 center = r.rigid()->bodies()[2].position;
    MALLOY_CHECK_TRUE(r.apply(Push{ball, {0, 0, 1}, {}}).empty());
    MALLOY_CHECK_TRUE(r.rigid()->bodies()[2].angular_velocity.y == spin.y &&
                      r.rigid()->bodies()[2].angular_velocity.x == spin.x);
    MALLOY_CHECK_TRUE(
        r.apply(Push{ball, {0, 0, 1}, Vec3{center.x, center.y + 0.5, center.z}}).empty());
    MALLOY_CHECK_FALSE(r.rigid()->bodies()[2].angular_velocity.x == spin.x &&
                       r.rigid()->bodies()[2].angular_velocity.y == spin.y);

    // The first charge is called what the scene calls it.
    Worlds c = worlds_of(busy(ScenarioType::Charges3D));
    bool found = false;
    for (const malloy::scenario::Quantity& row : c.readouts({{1, "Proton"}}))
    {
        found = found || row.label == "Speed of Proton";
        MALLOY_CHECK_FALSE(row.label == "Speed of charge 0");
    }
    MALLOY_CHECK_TRUE(found);
    MALLOY_CHECK_FALSE(worlds_of(blank_scene(ScenarioType::Charges3D)).readouts().empty());
    return 0;
}

// Two that were too fast to meet are named by their numbers, also after the list has
// shifted under them.
int test_missed_pairs()
{
    Scene scene = blank_scene(ScenarioType::Particles3D, Units::None);
    scene.science.settings.simulation.dt = 0.1;
    add(scene, made(ObjectKind::Particle3, {{"radius", {0.05}}, {"px", {0.9, 0.9, 0.9}}}),
        "Bystander");
    add(scene,
        made(ObjectKind::Particle3, {{"radius", {0.05}}, {"px", {-0.5, 0, 0}}, {"vx", {9, 0, 0}}}),
        "Fast");
    add(scene, made(ObjectKind::Particle3, {{"radius", {0.05}}, {"px", {0.1, 0, 0}}}));
    number_from_one(scene);
    Worlds w = worlds_of(scene);
    const auto row = [&] {
        for (const malloy::scenario::Quantity& r : w.readouts({{2, "Fast"}}))
        {
            if (r.label == "Missed collisions")
            {
                return r.text;
            }
        }
        return std::string{};
    };
    MALLOY_CHECK_EQ(row(), std::string{});
    MALLOY_CHECK_TRUE(w.step().ok());
    MALLOY_CHECK_EQ(row(), std::string{"1 (first: Fast and Particle 3 in step 1)"});
    for (const malloy::scenario::Quantity& r : worlds_of(busy(ScenarioType::Rigid3D)).readouts())
    {
        MALLOY_CHECK_TRUE(r.label != "Missed collisions" || r.text == "0");
    }
    // The list shifts, and then the other one goes.
    for (const Id gone : {Id{1}, Id{3}})
    {
        MALLOY_CHECK_TRUE(w.apply(Remove{gone}).empty() && w.step().ok());
        MALLOY_CHECK_EQ(row(), std::string{"1 (first: Fast and Particle 3 in step 1)"});
    }
    return 0;
}

double lost(const Worlds& w, Id id) { return w.inspect(id).back().components.at(0).value; }

// Objects that are too far out (issue #109, ADR 0029): who is marked, when, and what each
// change does to it. The rule itself is tested in tests/scenario/rounding_tests.cpp.
int test_too_far_out()
{
    for (const ScenarioType type : sciences)
    {
        if (type == ScenarioType::Pipes)
        {
            continue; // nothing there has a place that moves
        }
        const bool car = type == ScenarioType::Cars;
        const ObjectKind kind = type == ScenarioType::NBody3D       ? ObjectKind::Body3
                                : type == ScenarioType::Particles3D ? ObjectKind::Particle3
                                : type == ScenarioType::Rigid3D     ? ObjectKind::Sphere3
                                : type == ScenarioType::Springs3D   ? ObjectKind::SpringNode3
                                : type == ScenarioType::Charges3D   ? ObjectKind::Charge3
                                                                    : ObjectKind::Car;
        // Everything starts near the middle, where nothing is wrong. Nothing acts on
        // anything, and what has a size is small against the distances.
        Scene scene = blank_scene(type, Units::SI);
        auto& settings = scene.science.settings;
        settings.simulation.dt = 0.001;
        settings.particle3d_settings.bounds.min = Vec3{-1e14, -1e14, -1e14};
        settings.particle3d_settings.bounds.max = Vec3{1e14, 1e14, 1e14};
        settings.particle3d_settings.gravity = settings.rigid3d_settings.gravity = Vec3{};
        settings.nbody_settings.g = settings.charge3d_settings.k = 0;
        const auto thing = [&](double along, double aside, double speed) {
            return car ? made(kind, {{"position", {along}}, {"velocity", {speed}}})
                       : made(kind, {{"mass", {1.0}},
                                     {"radius", {0.1}},
                                     {"px", {along, aside, 0}},
                                     {"vx", {speed, 0, 0}}});
        };
        if (car)
        {
            add(scene, made(ObjectKind::Stretch, {{"length", {1e6}}, {"grade", {0}}}));
        }
        const Id still = add(scene, thing(500, 10, 0), "Station");
        const Id walker = add(scene, thing(300, 0, 1), "Walker");
        Worlds w = worlds_of(scene);
        const auto go = [&](int steps) {
            for (int i = 0; i < steps; ++i)
            {
                if (!w.step().ok())
                {
                    return false;
                }
            }
            return true;
        };
        MALLOY_CHECK_TRUE(go(100));
        MALLOY_CHECK_TRUE(w.too_far_out().empty());
        MALLOY_CHECK_EQ(w.inspect(walker).back().label, "Lost to rounding");
        MALLOY_CHECK_EQ(lost(w, still), 0.0);
        MALLOY_CHECK_TRUE(lost(w, walker) > 0.0 && lost(w, walker) < 1e-10);
        for (const malloy::scenario::Quantity& row : w.readouts())
        {
            MALLOY_CHECK_FALSE(row.label == "Too far out");
        }
        if (car)
        {
            // A road is at most 1e9 long here, where a place is 1e-7 wide.
            continue;
        }

        // Put far out, one after the other. What was lost before is forgotten.
        const double far = 4.5e12;
        const std::uint64_t print = w.print();
        MALLOY_CHECK_TRUE(w.apply(Set{still, "px", {far, 10, 0}}).empty());
        MALLOY_CHECK_TRUE(w.print() != print);
        MALLOY_CHECK_TRUE(w.apply(Set{walker, "px", {far, 0, 0}}).empty());
        MALLOY_CHECK_EQ(lost(w, walker), 0.0);
        const bool sized = type == ScenarioType::Rigid3D || type == ScenarioType::Particles3D;
        if (sized)
        {
            // The positions there are 1 mm apart, and a thousandth of these is 0.1 mm.
            const auto found = w.too_far_out();
            MALLOY_CHECK_EQ(found.size(), 2U);
            MALLOY_CHECK_EQ(found[0].id, still);
            MALLOY_CHECK_EQ(found[0].tick, 100U);
            MALLOY_CHECK_EQ(found[0].text, "is so far from 0, 0, 0 that it can only be at places "
                                           "9.8e-04 m apart. Build it nearer.");
            continue;
        }
        MALLOY_CHECK_TRUE(w.too_far_out().empty());
        MALLOY_CHECK_TRUE(go(100));
        auto found = w.too_far_out();
        MALLOY_CHECK_EQ(found.size(), 1U);
        MALLOY_CHECK_EQ(found[0].id, walker);
        MALLOY_CHECK_TRUE(found[0].tick >= 110 && found[0].tick <= 130);
        MALLOY_CHECK_TRUE(found[0].text.starts_with("has lost up to 0.0"));
        MALLOY_CHECK_TRUE(found[0].text.find(" m to rounding. It is so far from 0, 0, 0 that ") !=
                          std::string::npos);
        const malloy::scenario::Quantity row = w.readouts({{walker, "Anna"}}).back();
        MALLOY_CHECK_EQ(row.label, "Too far out");
        MALLOY_CHECK_EQ(row.text,
                        "1 (first: Anna in step " + std::to_string(found[0].tick) + ')');

        // What does not put it anywhere keeps the mark and the sum, and what is refused
        // does as well. A copy goes on by itself.
        const double before = lost(w, walker);
        MALLOY_CHECK_TRUE(w.apply(Set{walker, "mass", {2}}).empty());
        MALLOY_CHECK_TRUE(w.apply(Set{walker, "vx", {1, 0, 0}}).empty());
        MALLOY_CHECK_TRUE(w.apply(Push{walker, {0.5, 0, 0}, {}}).empty());
        MALLOY_CHECK_FALSE(w.apply(Set{walker, "px", {std::nan(""), 0, 0}}).empty());
        MALLOY_CHECK_EQ(lost(w, walker), before);
        MALLOY_CHECK_EQ(w.too_far_out().size(), 1U);
        const Worlds copy = w;
        MALLOY_CHECK_TRUE(go(10));
        MALLOY_CHECK_TRUE(lost(w, walker) > before);
        MALLOY_CHECK_EQ(lost(copy, walker), before);

        // The sums go with their objects when one before them is taken out, and a new one
        // starts at 0. Brought back, the walker is as good as new.
        const double later = lost(w, walker);
        MALLOY_CHECK_TRUE(w.apply(Remove{still}).empty());
        MALLOY_CHECK_EQ(lost(w, walker), later);
        MALLOY_CHECK_EQ(w.too_far_out().at(0).id, walker);
        MALLOY_CHECK_TRUE(w.apply(Add{Thing{90, {}, thing(3, 3, 0)}}).empty());
        MALLOY_CHECK_EQ(lost(w, 90), 0.0);
        MALLOY_CHECK_TRUE(w.apply(Set{walker, "px", {1, 0, 0}}).empty());
        MALLOY_CHECK_EQ(lost(w, walker), 0.0);
        MALLOY_CHECK_TRUE(w.too_far_out().empty());

        // One that is added where the positions are 16 m apart is marked at once, and goes
        // with its mark.
        MALLOY_CHECK_TRUE(w.apply(Add{Thing{91, {}, thing(1e17, 7, 0)}}).empty());
        MALLOY_CHECK_TRUE(w.too_far_out().empty()); // the nearest is far away
        MALLOY_CHECK_TRUE(w.apply(Add{Thing{92, {}, thing(1e17, 0, 0)}}).empty());
        MALLOY_CHECK_EQ(w.too_far_out().at(0).id, 92U);
        MALLOY_CHECK_TRUE(w.apply(Remove{92}).empty());
        MALLOY_CHECK_TRUE(w.too_far_out().empty());
    }
    return 0;
}

// What a mark and its words depend on besides the rule.
int test_far_out_in_small()
{
    const auto point = [](double x, double y, double speed) {
        return made(ObjectKind::Body3, {{"mass", {1.0}}, {"px", {x, y, 0}}, {"vx", {speed, 0, 0}}});
    };
    const auto go = [](Worlds& w, int steps) {
        for (int i = 0; i < steps; ++i)
        {
            if (!w.step().ok())
            {
                return false;
            }
        }
        return true;
    };
    Scene scene = blank_scene(ScenarioType::NBody3D, Units::None);
    scene.science.settings.simulation.dt = 0.001;
    scene.science.settings.nbody_settings.g = 0;
    Scene one = scene;

    // Those seen first are in front, whatever their place in the list, and without units
    // there is no m.
    const Id late = add(scene, point(4.5e12, 0, 0));
    const Id early = add(scene, point(4.5e12, 10, 1));
    Worlds two = worlds_of(scene);
    MALLOY_CHECK_TRUE(go(two, 30));
    MALLOY_CHECK_TRUE(two.apply(Set{late, "vx", {1, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(go(two, 30));
    const auto found = two.too_far_out();
    MALLOY_CHECK_EQ(found.size(), 2U);
    MALLOY_CHECK_EQ(found[0].id, early);
    MALLOY_CHECK_TRUE(found[0].tick < found[1].tick);
    MALLOY_CHECK_TRUE(found[0].text.find(" to rounding") != std::string::npos);
    MALLOY_CHECK_TRUE(found[0].text.find(" m ") == std::string::npos);

    // One alone that is stopped, by a set or a push, or slowed down, is not wrong for what
    // it lost on the way there.
    const Id alone = add(one, point(1, 0, 1));
    for (const Change& stop : {Change{Set{alone, "vx", {0, 0, 0}}},
                               Change{Push{alone, {-1, 0, 0}, {}}},
                               Change{Push{alone, {-1 + 1e-9, 0, 0}, {}}}})
    {
        Worlds w = worlds_of(one);
        MALLOY_CHECK_TRUE(go(w, 2000));
        MALLOY_CHECK_TRUE(w.apply(stop).empty());
        MALLOY_CHECK_TRUE(go(w, 1500));
        MALLOY_CHECK_TRUE(w.too_far_out().empty());
        MALLOY_CHECK_TRUE(lost(w, alone) > 0.0);
    }
    // Pushes that stop it all but for the last place of a number.
    one.things[0].object = point(1, 0, 0);
    Worlds nudged = worlds_of(one);
    for (const double push : {0.1, 0.2, -0.3})
    {
        MALLOY_CHECK_TRUE(nudged.apply(Push{alone, {push, 0, 0}, {}}).empty());
        MALLOY_CHECK_TRUE(go(nudged, 1100));
    }
    const double left = number(*nudged.object(alone), "vx");
    MALLOY_CHECK_TRUE(left != 0.0 && std::abs(left) < 1e-16);
    MALLOY_CHECK_TRUE(nudged.too_far_out().empty());
    // And one that is pushed far out has its thousand steps from there.
    Scene still = one;
    still.things[0].object = point(1e17, 0, 0);
    Worlds w = worlds_of(still);
    MALLOY_CHECK_TRUE(go(w, 1500));
    MALLOY_CHECK_TRUE(w.apply(Push{alone, {1, 0, 0}, {}}).empty());
    MALLOY_CHECK_TRUE(go(w, 990));
    MALLOY_CHECK_TRUE(w.too_far_out().empty());
    MALLOY_CHECK_TRUE(go(w, 10));
    MALLOY_CHECK_EQ(w.too_far_out().at(0).tick, 2500U);
    // So has one that is put there late.
    Worlds brought = worlds_of(still);
    MALLOY_CHECK_TRUE(go(brought, 1500));
    MALLOY_CHECK_TRUE(brought.apply(Set{alone, "vx", {1, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(go(brought, 500));
    MALLOY_CHECK_TRUE(brought.apply(Set{alone, "px", {2e17, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(go(brought, 1000));
    MALLOY_CHECK_EQ(brought.too_far_out().at(0).tick, 3000U);

    // One that flew fast and is then set to creep has the way of the creeping behind it, as
    // a body and as a car.
    for (const bool car : {false, true})
    {
        Scene fast = blank_scene(car ? ScenarioType::Cars : ScenarioType::NBody3D, Units::SI);
        fast.science.settings.simulation.dt = 0.001;
        const Id flier = add(fast, car ? made(ObjectKind::Car, {{"drag_constant", {0}},
                                                               {"drag_linear", {0}},
                                                               {"drag_square", {0}},
                                                               {"position", {1e13}},
                                                               {"velocity", {1e6}}})
                                      : point(1e13, 0, 1e6));
        Worlds far = worlds_of(fast);
        MALLOY_CHECK_TRUE(go(far, 1000));
        MALLOY_CHECK_TRUE(far.too_far_out().empty());
        const double before = lost(far, flier);
        // What the world itself refuses leaves the sum alone as well.
        if (!car)
        {
            MALLOY_CHECK_FALSE(far.apply(Set{flier, "px", {1e300, 0, 0}}).empty());
        }
        MALLOY_CHECK_EQ(lost(far, flier), before);
        const Set creep =
            car ? Set{flier, "velocity", {1e-3}} : Set{flier, "vx", {1e-3, 0, 0}};
        MALLOY_CHECK_TRUE(far.apply(creep).empty());
        MALLOY_CHECK_TRUE(go(far, 1000));
        MALLOY_CHECK_EQ(far.too_far_out().size(), 1U);
    }

    // One that has lost much, and stands still when another is put beside it.
    Scene wide = blank_scene(ScenarioType::NBody3D, Units::SI);
    wide.science.settings.simulation.dt = 0.001;
    wide.science.settings.nbody_settings.g = 0;
    const Id walker = add(wide, point(4.5e12, 0, 1));
    const Id other = add(wide, point(4.5e12, 1e6, 0));
    Worlds meet = worlds_of(wide);
    MALLOY_CHECK_TRUE(go(meet, 1000));
    MALLOY_CHECK_TRUE(meet.apply(Set{walker, "vx", {0, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(go(meet, 1000));
    MALLOY_CHECK_TRUE(meet.too_far_out().empty());
    Worlds flown = meet;
    MALLOY_CHECK_TRUE(meet.apply(Set{other, "px", {4.5e12, 11, 0}}).empty());
    MALLOY_CHECK_TRUE(go(meet, 10));
    MALLOY_CHECK_EQ(meet.too_far_out().at(0).id, walker);
    // Or comes by itself, 1e6 m in 100 steps, and stays there.
    MALLOY_CHECK_TRUE(flown.apply(Set{other, "vx", {0, -1e7, 0}}).empty());
    MALLOY_CHECK_TRUE(go(flown, 99));
    MALLOY_CHECK_TRUE(flown.apply(Set{other, "vx", {0, -9.99e6, 0}}).empty());
    MALLOY_CHECK_TRUE(go(flown, 1));
    MALLOY_CHECK_TRUE(flown.apply(Set{other, "vx", {0, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(go(flown, 850));
    MALLOY_CHECK_TRUE(flown.too_far_out().empty());
    MALLOY_CHECK_TRUE(go(flown, 50));
    MALLOY_CHECK_EQ(flown.too_far_out().at(0).id, walker);
    MALLOY_CHECK_EQ(flown.too_far_out().at(0).tick, 3000U);

    // Cars, whose place and speed have other names, are far from the start of a road.
    Scene road = blank_scene(ScenarioType::Cars, Units::SI);
    road.science.settings.simulation.dt = 0.001;
    const Id parked = add(road, made(ObjectKind::Car, {{"position", {5}}, {"velocity", {0}}}));
    const Id car = add(road, made(ObjectKind::Car, {{"position", {0}}, {"velocity", {20}}}));
    Worlds cars = worlds_of(road);
    MALLOY_CHECK_TRUE(go(cars, 2000));
    MALLOY_CHECK_TRUE(lost(cars, car) > 0.0);
    MALLOY_CHECK_TRUE(cars.apply(Set{car, "position", {1}}).empty());
    MALLOY_CHECK_EQ(lost(cars, car), 0.0);
    MALLOY_CHECK_TRUE(go(cars, 2000));
    MALLOY_CHECK_TRUE(cars.apply(Remove{parked}).empty());
    MALLOY_CHECK_TRUE(cars.apply(Set{car, "velocity", {0}}).empty());
    MALLOY_CHECK_TRUE(go(cars, 1100));
    MALLOY_CHECK_TRUE(cars.too_far_out().empty());
    MALLOY_CHECK_TRUE(cars.apply(Set{car, "position", {1e17}}).empty());
    MALLOY_CHECK_TRUE(
        cars.apply(Add{Thing{50, {}, made(ObjectKind::Car, {{"position", {1e17 + 32}}})}}).empty());
    MALLOY_CHECK_TRUE(cars.too_far_out().at(0).text.starts_with(
        "is so far from the start of its road that it can only be at places 16 m apart."));

    // A copy takes the sums with it.
    const std::size_t empty = worlds_of(blank_scene(ScenarioType::NBody3D)).bytes();
    MALLOY_CHECK_TRUE(two.bytes() - empty > 2 * 2 * sizeof(malloy::nbody::Body3D) + 2 * 64);
    return 0;
}

// The limits of a scenario file hold for a change as well: a thousand ground planes, and
// two million points where things could touch.
int test_limits()
{
    Worlds w = worlds_of(blank_scene(ScenarioType::Rigid3D)); // its floor is 1
    const auto wall = [](Id id)
    {
        return Add{{id, "",
                    made(ObjectKind::Plane3,
                         {{"nx", {0, 0, 1}}, {"offset", {-1.0 - static_cast<double>(id)}}})}};
    };
    Id id = 3;
    for (; id < 2000 && w.apply(wall(id)).empty(); ++id)
    {
    }
    MALLOY_CHECK_EQ(id, Id{1002});
    const malloy::scenario::Scenario now = w.moment();
    MALLOY_CHECK_TRUE(malloy::scenario::limit_error(now).empty());
    MALLOY_CHECK_TRUE(refused(w, wall(id)).find("ground") != std::string::npos);
    MALLOY_CHECK_TRUE(w.apply(Remove{1}).empty() && w.apply(wall(id)).empty());

    Scene crowd = blank_scene(ScenarioType::Rigid3D);
    for (int i = 0; i < 1999; ++i)
    {
        add(crowd, made(ObjectKind::Sphere3,
                        {{"radius", {0.1}}, {"px", {i % 50 * 1.0, i / 50 * 1.0, 1}}}));
    }
    const Id point = add(crowd, made(ObjectKind::RigidBody3, {{"px", {0, 0, 9}}}));
    Worlds full = worlds_of(crowd);
    MALLOY_CHECK_FALSE(refused(full, Set{point, "radius", {0.1}}) == "it was taken");
    MALLOY_CHECK_EQ(full.apply(Set{point, "radius", {0.1}}).front().field, std::string{"radius"});
    return 0;
}

// What a copy takes grows with what is in it.
int test_bytes()
{
    for (const ScenarioType type : sciences)
    {
        Worlds w = worlds_of(busy(type));
        const std::size_t before = w.bytes();
        Object more = *w.object(3);
        malloy::scenario::values_of(more, place_of(type))[0] += 5.0;
        MALLOY_CHECK_TRUE(type == ScenarioType::Particles3D ||
                          w.apply(Add{{20, "", more}}).empty());
        MALLOY_CHECK_TRUE(type == ScenarioType::Particles3D ||
                          w.bytes() >= before + 2 * 7 * sizeof(double));
    }
    Worlds floor = worlds_of(busy(ScenarioType::Rigid3D));
    const std::size_t one_plane = floor.bytes();
    MALLOY_CHECK_TRUE(
        floor.apply(Add{{20, "", made(ObjectKind::Plane3, {{"nx", {0, 0, 1}}, {"offset", {-9}}})}})
            .empty());
    MALLOY_CHECK_EQ(floor.bytes(), one_plane + sizeof(Id) + sizeof(malloy::collide::Plane3));
    Worlds net = worlds_of(busy(ScenarioType::Springs3D));
    const std::size_t nodes = net.bytes();
    const Object another = made(ObjectKind::SpringNode3, {{"px", {9, 9, 9}}});
    MALLOY_CHECK_TRUE(net.apply(Add{{20, "", another}}).empty());
    // Its Id, its kind, the body twice and the force on it.
    MALLOY_CHECK_TRUE(net.bytes() >= nodes + sizeof(Id) + 2 * 7 * sizeof(double) + sizeof(Vec3));
    MALLOY_CHECK_TRUE(net.apply(Remove{20}).empty() && net.bytes() == nodes);
    const std::size_t joined = net.bytes();
    MALLOY_CHECK_TRUE(net.apply(Remove{5}).empty());
    MALLOY_CHECK_EQ(net.bytes(), joined - sizeof(Id) - sizeof(malloy::springs::Spring));
    Worlds pile = worlds_of(busy(ScenarioType::Rigid3D));
    const std::size_t apart = pile.bytes();
    for (int i = 0; i < 10; ++i)
    {
        pile.step();
    }
    MALLOY_CHECK_TRUE(pile.bytes() > apart); // the contacts it remembers
    return 0;
}

// 400 random changes to each science: every number still points at its own object,
// and what is refused moves nothing.
int test_random_changes()
{
    std::mt19937_64 random{20270101};
    const auto pick = [&](std::uint64_t n) { return random() % n; };
    const auto real = [&](double low, double high) {
        return low + (high - low) * static_cast<double>(random() >> 11U) * 0x1p-53;
    };
    int taken = 0;
    int turned_down = 0;
    for (const ScenarioType type : sciences)
    {
        Worlds w = worlds_of(busy(type));
        std::map<Id, Object> mine; // what each object was after the last change to it
        const auto read_all = [&] {
            mine.clear();
            for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
            {
                for (const Id id : w.ids(kind))
                {
                    mine.emplace(id, *w.object(id));
                }
            }
        };
        read_all();
        Id next = 100;
        for (int i = 0; i < 400; ++i)
        {
            const std::vector<ObjectKind> kinds = malloy::scenario::kinds(type);
            Change change = Remove{0};
            auto some = mine.begin();
            std::advance(some, static_cast<std::ptrdiff_t>(pick(mine.size() + 1)));
            const Id id = some == mine.end() ? 9999 : some->first;
            switch (pick(4))
            {
            case 0:
            {
                Object object = made(kinds[pick(kinds.size())],
                                     {{"px", {real(-0.9, 0.9), real(-0.9, 0.9), real(1, 9)}},
                                      {"position", {real(-50, 150)}},
                                      {"grade", {real(-0.2, 0.2)}},
                                      {"nx", {0, real(-1, 1), 1}},
                                      {"offset", {real(-9, -5)}}});
                if (malloy::scenario::entity_kind(object.kind) == EntityKind::Spring)
                {
                    const std::vector<Id>& nodes = w.ids(EntityKind::Body);
                    for (const char* const end : malloy::scenario::end_names(object.kind))
                    {
                        if (!nodes.empty())
                        {
                            malloy::scenario::values_of(object, end)[0] =
                                static_cast<double>(nodes[pick(nodes.size())]);
                        }
                    }
                }
                change = Add{{next++, "", object}};
                break;
            }
            case 1:
                change = Remove{id};
                break;
            default:
            {
                if (some == mine.end())
                {
                    change = Set{id, "mass", {1}};
                    break;
                }
                const auto fields = malloy::scenario::fields(some->second.kind);
                const malloy::scenario::Field& field = fields[pick(fields.size())];
                Set set{
                    id, std::string{field.names}.substr(0, std::string{field.names}.find(' ')), {}};
                for (std::size_t v = 0; v < field.count; ++v)
                {
                    set.values.push_back(field.index ? static_cast<double>(pick(120))
                                                     : real(-0.3, 1.5));
                }
                if (set.field == "axisx" || set.field == "angle")
                {
                    set = {id, "turn", {real(-1, 1), real(-1, 1), real(0.1, 1), real(-1, 3)}};
                }
                change = set;
            }
            }
            const auto before = bits(w);
            if (!w.apply(change).empty())
            {
                ++turned_down;
                MALLOY_CHECK_TRUE(bits(w) == before);
                continue;
            }
            ++taken;
            if (const Add* const add = std::get_if<Add>(&change))
            {
                MALLOY_CHECK_TRUE(alike(add->thing.object, *w.object(add->thing.id)) ||
                                  add->thing.object.kind == ObjectKind::Plane3);
                mine.emplace(add->thing.id, *w.object(add->thing.id));
            }
            else if (std::get_if<Remove>(&change) != nullptr)
            {
                mine.erase(id);
            }
            else
            {
                // All of it stays but the field, as far as a turned body can say, and the
                // moments of a shape grow with its mass.
                const Set& set = std::get<Set>(change);
                Object expected = mine.at(id);
                if (expected.kind == ObjectKind::Shape3 && set.field == "mass")
                {
                    const double times = set.values[0] / expected.values[0];
                    for (double& moment : malloy::scenario::values_of(expected, "Ix"))
                    {
                        moment *= times;
                    }
                }
                const bool turn = set.field == "turn";
                const auto wanted =
                    malloy::scenario::values_of(expected, turn ? "axisx" : set.field);
                std::copy(set.values.begin(), set.values.end(), wanted.data());
                MALLOY_CHECK_TRUE(alike(expected, *w.object(id)) || set.field == "nx");
                mine.at(id) = *w.object(id);
                const auto now = malloy::scenario::values_of(mine.at(id), set.field);
                for (std::size_t v = 0; v < now.size() && set.field != "nx"; ++v)
                {
                    MALLOY_CHECK_EQ(now[v], set.values[v]);
                }
            }
            for (const auto& [number, object] : mine)
            {
                MALLOY_CHECK_TRUE(w.object(number) == object);
            }
            if (i % 20 == 19)
            {
                // Water that is put where it cannot leave stops a run, which then says so.
                MALLOY_CHECK_TRUE(w.step().ok() || w.stuck());
                read_all();
            }
        }
    }
    MALLOY_CHECK_TRUE(taken > 600 && turned_down > 200);
    return 0;
}
} // namespace

int worlds_tests()
{
    return test_every_change() != 0 || test_settings() != 0 || test_changes_as_values() != 0 ||
                   test_turns_and_kinds() != 0 || test_bytes() != 0 ||
                   test_springs_planes_and_shapes() != 0 || test_missed_pairs() != 0 ||
                   test_too_far_out() != 0 || test_far_out_in_small() != 0 ||
                   test_limits() != 0 || test_random_changes() != 0
               ? 1
               : 0;
}
