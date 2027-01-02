#include <test_check.hpp>

#include <cmath>
#include <random>
#include <string>

#include <malloy/scene/forecast.hpp>

#include "scenes.hpp"

using namespace scene_tests;
using malloy::sim_core::StepStatus;

namespace
{
using Bits = std::vector<std::uint64_t>;

// The state at every tick, by running a record from the start and looking.
std::vector<Bits> all_of(const Record& record, std::uint64_t ticks)
{
    Timeline run = begun(record);
    std::vector<Bits> out{bits(run.worlds())};
    while (run.tick() < ticks && run.step().ok())
    {
        out.push_back(bits(run.worlds()));
    }
    return out;
}

int test_a_record_is_the_run()
{
    std::mt19937_64 random{11};
    for (const ScenarioType type : sciences)
    {
        Timeline run = changed_run(type);
        MALLOY_CHECK_EQ(run.tick(), std::uint64_t{120});
        // The pipe of the lake that is taken out goes with it.
        MALLOY_CHECK_EQ(run.changes().size(), std::size_t{type == ScenarioType::Pipes ? 8U : 7U});
        const std::vector<Bits> states = all_of(run.record(), 120);
        MALLOY_CHECK_EQ(states.size(), std::size_t{121});
        MALLOY_CHECK_TRUE(states[120] == bits(run.worlds()));

        // To fifty moments in any order, and the same one every time. With few copies
        // and with many.
        for (const Keep keep : {Keep{}, Keep{3, 1U << 30U}, Keep{64, 1}})
        {
            Timeline other = changed_run(type, keep);
            for (int i = 0; i < 50; ++i)
            {
                const std::uint64_t tick = random() % 121;
                MALLOY_CHECK_TRUE(other.go_to(tick) == StepStatus::Ok);
                MALLOY_CHECK_EQ(other.tick(), tick);
                MALLOY_CHECK_TRUE(bits(other.worlds()) == states[tick]);
                MALLOY_CHECK_EQ(other.label(2),
                                tick >= 60 ? std::string{"Heavy"} : find(other.start(), 2)->name);
                MALLOY_CHECK_EQ(other.reached(), std::uint64_t{120});
                MALLOY_CHECK_TRUE(other.changes() == run.changes());
            }
            other.go_near(50);
            MALLOY_CHECK_TRUE(other.tick() <= 50);
            MALLOY_CHECK_TRUE(bits(other.worlds()) == states[other.tick()]);
            const std::uint64_t here = other.tick();
            other.go_near(90);
            MALLOY_CHECK_EQ(other.tick(), here);
        }
        MALLOY_CHECK_FALSE(run.refused().has_value());
    }
    return 0;
}

int test_undo_and_redo()
{
    for (const ScenarioType type : sciences)
    {
        for (const Keep keep : {Keep{}, Keep{2, 1}})
        {
            Timeline run = changed_run(type, keep);
            const Record whole = run.record();
            MALLOY_CHECK_TRUE(run.unsaved());

            // Back through all of them. Each leaves the run as it was just before the
            // change, which is the run of the shorter list.
            std::vector<std::uint64_t> ticks;
            std::vector<Record> records;
            while (run.can_undo())
            {
                records.push_back(run.record());
                run.undo();
                ticks.push_back(run.tick());
                MALLOY_CHECK_TRUE(run.record().changes.size() < records.back().changes.size());
                MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), run.tick()).back());
                MALLOY_CHECK_EQ(run.done(), run.changes().size());
            }
            // The name moved no clock.
            std::vector<std::uint64_t> expected{95, 80, 80, 45, 20, 20};
            if (type != ScenarioType::Springs3D)
            {
                expected.insert(expected.begin() + 1, 80); // the setting
            }
            MALLOY_CHECK_TRUE(ticks == expected);
            MALLOY_CHECK_TRUE(run.changes().empty() && !run.unsaved());
            run.undo();
            MALLOY_CHECK_EQ(run.tick(), std::uint64_t{20});
            run.go_to(120);
            MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of({busy(type), {}}, 120).back());

            // And forward again through the same states.
            while (run.can_redo())
            {
                run.redo();
                MALLOY_CHECK_TRUE(run.record().changes == records.back().changes);
                MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), run.tick()).back());
                records.pop_back();
            }
            MALLOY_CHECK_TRUE(records.empty() && run.changes() == whole.changes);
            run.redo();
            MALLOY_CHECK_EQ(run.tick(), std::uint64_t{95});
            run.go_to(120);
            MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(whole, 120).back());
        }
    }
    return 0;
}

// Undo while the change is still ahead takes it off the list and moves nothing.
int test_undo_after_going_back()
{
    Timeline run = changed_run(ScenarioType::Rigid3D);
    run.go_to(50);
    const Bits here = bits(run.worlds());
    run.undo();
    run.undo();
    run.undo();
    MALLOY_CHECK_TRUE(run.tick() == 50 && bits(run.worlds()) == here);
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{4});
    run.redo(); // and putting it back goes to it
    MALLOY_CHECK_TRUE(run.tick() == 80 && run.changes().size() == 5 && run.done() == 5);
    run.go_to(100);
    MALLOY_CHECK_FALSE(run.worlds().has(1));
    MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), 100).back());

    // A change now drops what is ahead, and redo with it.
    run.go_to(70);
    MALLOY_CHECK_TRUE(run.change(Set{2, "mass", {9}}).empty());
    MALLOY_CHECK_FALSE(run.can_redo());
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{5});
    MALLOY_CHECK_EQ(run.reached(), std::uint64_t{70});
    run.go_to(110);
    MALLOY_CHECK_TRUE(run.worlds().has(1));
    MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), 110).back());
    return 0;
}

// Going back inside a future that replaced another one: nothing of the first is left,
// neither after a change, nor after an undo, nor after a name that dropped one.
int test_a_new_future()
{
    for (const Keep keep : {Keep{}, Keep{2, 1}})
    {
        for (int way = 0; way < 3; ++way)
        {
            Timeline run = begun(Record{busy(ScenarioType::NBody3D), {}}, keep);
            run.go_to(20);
            run.change(Set{2, "mass", {9}});
            run.go_to(37);
            run.change(Push{3, {0.1, 0, 0}, {}});
            run.go_to(60);
            if (way == 0)
            {
                run.undo();
                run.undo();
            }
            else
            {
                run.go_to(18);
                run.change(way == 1 ? Change{Set{3, "mass", {2}}} : Change{SetName{3, "Comet"}});
                MALLOY_CHECK_EQ(run.reached(), std::uint64_t{18});
            }
            run.go_to(60);
            const std::vector<Bits> states = all_of(run.record(), 60);
            for (const std::uint64_t tick : {37, 40, 20, 59})
            {
                run.go_to(tick);
                MALLOY_CHECK_TRUE(bits(run.worlds()) == states[tick]);
            }
        }
    }

    // A name given in the past drops nothing when nothing is ahead.
    Timeline run = begun(busy(ScenarioType::NBody3D));
    run.go_to(60);
    run.go_to(20);
    run.change(SetName{2, "Ann"});
    MALLOY_CHECK_EQ(run.reached(), std::uint64_t{60});
    run.change({Set{2, "mass", {2}}, SetName{2, "Bea"}});
    MALLOY_CHECK_EQ(run.reached(), std::uint64_t{20});
    // And no change at all is none.
    run.undo();
    MALLOY_CHECK_TRUE(run.change(std::vector<Change>{}).empty() && run.can_redo());
    return 0;
}

// The copies that make going back cheap: where a run comes to rest without a step.
int test_copies()
{
    const Scene scene = busy(ScenarioType::NBody3D);
    const auto stops = [](Timeline& run) { // how many copies there are on the way back
        std::size_t count = 0;
        while (run.tick() > 0)
        {
            run.go_near(run.tick() - 1);
            ++count;
        }
        return count;
    };
    Timeline few = begun(Record{scene, {}}, Keep{8, std::size_t{1} << 30U});
    few.go_to(1000);
    few.go_near(700);
    MALLOY_CHECK_TRUE(few.tick() > 700 - 256 && few.tick() <= 700);
    few.go_to(1000);
    const std::size_t at_most_8 = stops(few);
    MALLOY_CHECK_TRUE(at_most_8 >= 4 && at_most_8 <= 8);
    // Going over the same ticks again keeps nothing twice.
    for (int i = 0; i < 5; ++i)
    {
        few.go_to(1000);
        few.go_to(100);
    }
    few.go_to(1000);
    MALLOY_CHECK_EQ(stops(few), at_most_8);
    Timeline small = begun(Record{scene, {}}, Keep{1000, Worlds::make(scene)->bytes() * 6});
    small.go_to(500);
    const std::size_t at_most_6 = stops(small);
    MALLOY_CHECK_TRUE(at_most_6 >= 3 && at_most_6 <= 6);

    // Going near to where the run is, or ahead, moves nothing.
    Timeline run = begun(Record{scene, {}}, Keep{2, 1});
    run.go_to(61);
    run.go_near(61);
    MALLOY_CHECK_EQ(run.tick(), std::uint64_t{61});

    // The newest changes are undone without a step: four however little may be kept, and
    // sixteen when there is room. A run that is opened again is no different.
    for (const std::size_t kept : {std::size_t{4}, std::size_t{16}})
    {
        const Keep keep{2, kept == 4 ? 1 : std::size_t{1} << 30U};
        Timeline first = begun(Record{scene, {}}, keep);
        for (std::uint64_t i = 1; i <= 20; ++i)
        {
            first.go_to(i * 13);
            first.change(Push{3, {0.01, 0, 0}, {}});
        }
        Timeline opened = begun(first.record(), keep);
        opened.go_to(270);
        for (Timeline* const one : {&first, &opened})
        {
            for (std::uint64_t i = 20; i > 20 - kept; --i)
            {
                MALLOY_CHECK_EQ(one->undo_near(), i * 13);
                MALLOY_CHECK_EQ(one->tick(), i * 13);
            }
            MALLOY_CHECK_EQ(one->undo_near(), (20 - kept) * 13);
            MALLOY_CHECK_TRUE(one->tick() < (20 - kept) * 13);
        }
    }

    // A new future after a long run is kept as closely as the first one was.
    Timeline again = begun(scene);
    again.change(Push{3, {0.01, 0, 0}, {}});
    again.go_to(20000);
    again.undo();
    again.change(Push{3, {0.02, 0, 0}, {}});
    again.go_to(2000);
    again.go_near(1999);
    MALLOY_CHECK_TRUE(again.tick() >= 1999 - 64);
    return 0;
}

// Undo and redo one step() at a time, pressed again before the run is there, and with
// something else done on the way.
int test_near_and_again()
{
    Timeline one = begun(Record{busy(ScenarioType::Rigid3D), {}}, Keep{2, 1});
    for (std::uint64_t i = 1; i <= 12; ++i)
    {
        one.go_to(i * 11);
        one.change(Push{3, {0.05, 0, 0.1}, {}});
    }
    Timeline two = one;
    for (int i = 0; i < 9; ++i)
    {
        one.undo();
    }
    std::uint64_t target = 0;
    for (int i = 0; i < 9; ++i)
    {
        target = two.undo_near();
        two.step(); // not there yet, and pressed again
    }
    MALLOY_CHECK_TRUE(target == 44 && one.tick() == 44);
    while (two.tick() < target)
    {
        MALLOY_CHECK_TRUE(two.step().ok());
    }
    MALLOY_CHECK_TRUE(bits(one.worlds()) == bits(two.worlds()) && one.changes() == two.changes());
    MALLOY_CHECK_EQ(two.redo_near(), std::uint64_t{44});
    MALLOY_CHECK_EQ(two.redo_near(), std::uint64_t{55});
    MALLOY_CHECK_EQ(two.undo_near(), std::uint64_t{55});
    MALLOY_CHECK_EQ(two.redo_near(), std::uint64_t{55});
    // A change takes the steps that are left first.
    MALLOY_CHECK_TRUE(two.change(Set{2, "mass", {4}}).empty());
    MALLOY_CHECK_TRUE(two.tick() == 55 && two.changes().back().tick == 55);
    MALLOY_CHECK_TRUE(bits(two.worlds()) == all_of(two.record(), 55).back());
    // And going somewhere forgets them.
    two.undo_near();
    two.undo_near();
    two.go_to(3);
    MALLOY_CHECK_TRUE(two.change(Set{2, "mass", {4}}).empty() && two.tick() == 3);
    return 0;
}

// What a run that was opened knows before it has been anywhere.
int test_an_opened_run()
{
    // How far it has come is not where undo and redo lead.
    const Record far{busy(ScenarioType::NBody3D), {{50, 1, Set{2, "mass", {2}}}}};
    Timeline run = begun(far);
    run.undo();
    MALLOY_CHECK_EQ(run.redo_near(), std::uint64_t{50});
    MALLOY_CHECK_TRUE(run.tick() == 0 && run.reached() == 0);
    // Going near to where it is stops it there.
    run.step();
    run.go_near(1);
    MALLOY_CHECK_TRUE(run.change(SetName{2, "Ann"}).empty() && run.tick() == 1);

    // A step that fails on the way is said, and no change is made short of its place.
    Record failing{busy(ScenarioType::Charges3D), {}};
    failing.changes = {{2, 1, setting(begun(failing).worlds(), "coulomb", {1e305})},
                       {9, 2, Set{1, "mass", {2}}}};
    Timeline stuck = begun(failing);
    stuck.undo();
    MALLOY_CHECK_FALSE(stuck.redo() == malloy::sim_core::StepStatus::Ok);
    stuck.undo();
    stuck.go_to(0);
    MALLOY_CHECK_EQ(stuck.redo_near(), std::uint64_t{9});
    MALLOY_CHECK_TRUE(first(stuck.change(Set{1, "mass", {3}})).starts_with("the run stopped"));
    MALLOY_CHECK_TRUE(stuck.changes() == failing.changes);
    // Having been told, one can go on from where the run stands.
    MALLOY_CHECK_TRUE(stuck.change(Set{1, "mass", {3}}).empty() && stuck.tick() == 2);

    // The list can be read whatever is in it.
    Timeline odd = begun(Record{busy(ScenarioType::Springs3D),
                                {{0, 1, Set{4, "a", {1e300}}}, {0, 2, SetName{44, "Ghost"}}}});
    MALLOY_CHECK_EQ(odd.describe(odd.changes()[0].change),
                    std::string{"Spring 4: First node 1.00000e+300"});
    MALLOY_CHECK_EQ(odd.describe(odd.changes()[1].change), std::string{"Name Object 44 Ghost"});

    // So many groups that there is no room for more.
    Record full{busy(ScenarioType::NBody3D), {{0, max_id, Set{2, "mass", {2}}}}};
    MALLOY_CHECK_FALSE(Timeline::begin(full).run.has_value());
    full.changes[0].group = max_id / 2;
    Timeline last = begun(full);
    MALLOY_CHECK_TRUE(last.change(Set{2, "mass", {3}}).empty());
    return 0;
}

int test_words()
{
    Scene scene = busy(ScenarioType::Springs3D);
    scene.units = Units::SI;
    Timeline run = begun(scene);
    const auto said = [&](const Change& change) { return run.describe(change); };
    MALLOY_CHECK_EQ(said(Set{1, "mass", {2.5}}), std::string{"Left bead: Mass 2.5 kg"});
    MALLOY_CHECK_EQ(said(Set{3, "px", {1, 2, -3}}),
                    std::string{"Node 3: Position (world) 1, 2, -3 m"});
    MALLOY_CHECK_EQ(said(Set{4, "b", {2}}), std::string{"Spring 4: Second node Right bead"});
    MALLOY_CHECK_EQ(said(Set{77, "mass", {2}}), std::string{"Object 77: mass 2"});
    MALLOY_CHECK_EQ(said(Push{2, {0, 1, 0}, {}}), std::string{"Push Right bead 0, 1, 0 kg m/s"});
    MALLOY_CHECK_EQ(said(Remove{5}), std::string{"Remove Link"});
    MALLOY_CHECK_EQ(said(Add{{9, "New", made(ObjectKind::SpringNode3, {})}}),
                    std::string{"Add New"});
    MALLOY_CHECK_EQ(said(SetName{1, "Anchor"}), std::string{"Name Node 1 Anchor"});
    MALLOY_CHECK_EQ(said(SetName{1, ""}), std::string{"Node 1 has no name"});
    MALLOY_CHECK_EQ(said(SetName{6, "Net"}), std::string{"Name Springs Net"});
    Timeline rigid = begun(busy(ScenarioType::Rigid3D));
    MALLOY_CHECK_EQ(rigid.describe(setting(rigid.worlds(), "friction", {0.25})),
                    std::string{"Friction coefficient 0.25"});
    MALLOY_CHECK_EQ(rigid.describe(setting(rigid.worlds(), "gravity", {0, 0, -1.6})),
                    std::string{"Gravity (world) 0, 0, -1.6 L / T^2"});
    MALLOY_CHECK_EQ(rigid.describe(Set{2, "turn", {0, 0, 1, 0.5}}),
                    std::string{"Crate: turned 28.6479 degrees about 0, 0, 1"});
    MALLOY_CHECK_EQ(rigid.describe(Set{2, "turn", {0, 0, 1, 123.456789 * 3.14159265358979324 / 180}},
                                   true),
                    std::string{"Crate: turned 123.456789 degrees about 0, 0, 1"});

    // The name of the science is a name like any other.
    MALLOY_CHECK_TRUE(run.change(SetName{6, "Net"}).empty());
    MALLOY_CHECK_TRUE(run.label(6) == "Net" && run.now().science.name == "Net" &&
                      run.now().science.id == 6);
    run.undo();
    MALLOY_CHECK_TRUE(run.label(6) == "Springs" && run.now().science.name.empty());
    scene.science.name = "Bridge";
    Timeline named = begun(scene);
    named.go_to(9);
    named.go_to(2);
    MALLOY_CHECK_TRUE(named.label(6) == "Bridge" && named.now().science.name == "Bridge");
    return 0;
}

// What an object is called when it is not there.
int test_labels()
{
    Timeline run = begun(busy(ScenarioType::NBody3D));
    const Object far = made(ObjectKind::Body3, {{"px", {8, 8, 8}}});
    run.go_to(10);
    Id nova = no_id;
    run.add(far, "Nova", &nova);
    run.go_to(5);
    MALLOY_CHECK_TRUE(nova == 5 && run.label(nova) == "Body 5"); // it has no name yet
    run.go_to(10);
    run.change(SetName{2, ""});
    run.remove(2);
    MALLOY_CHECK_EQ(run.label(2), std::string{"Body 2"});
    run.undo();
    run.undo();
    run.undo();
    MALLOY_CHECK_TRUE(run.label(nova) == "Body 5" && !run.names().contains(nova));

    Timeline net = begun(busy(ScenarioType::Springs3D));
    net.go_to(3);
    Id node = no_id;
    Id spring = no_id;
    net.add(made(ObjectKind::SpringNode3, {{"px", {3, 3, 3}}}), "", &node);
    net.add(made(ObjectKind::Spring, {{"a", {1}}, {"b", {static_cast<double>(node)}}}), "",
            &spring);
    net.go_to(0);
    MALLOY_CHECK_TRUE(net.label(node) == "Node 7" && net.label(spring) == "Spring 8");

    // A problem speaks of an object by the name it has, or would have had.
    Object massless = far;
    malloy::scenario::values_of(massless, "mass")[0] = 0;
    Id none = 77;
    MALLOY_CHECK_EQ(first(run.add(massless, "", &none)),
                    std::string{"Body 6: mass must be above 0"});
    MALLOY_CHECK_EQ(none, Id{77});
    MALLOY_CHECK_EQ(run.add(far, "a\nb").front().who, std::string{"Body 7"});
    const Id bead = run.new_id();
    MALLOY_CHECK_EQ(first(run.change({Add{{bead, "Bead", far}}, Set{bead, "mass", {0}}})),
                    std::string{"Bead: mass must be above 0"});
    MALLOY_CHECK_EQ(run.change(Add{{50, "", far}}).front().id, Id{50});
    return 0;
}

// What is typed or dragged is one step back, and at one tick one line in the list.
int test_fields()
{
    Timeline run = begun(busy(ScenarioType::Rigid3D));
    run.go_to(10);
    const Bits before = bits(run.worlds());
    MALLOY_CHECK_TRUE(run.change(Set{3, "mass", {7}}).empty()); // something else at this tick
    for (int i = 1; i <= 60; ++i)
    {
        MALLOY_CHECK_TRUE(run.change(Set{2, "px", {i * 0.1, 0, 4}}, "drag").empty());
    }
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2});
    MALLOY_CHECK_EQ(run.worlds().rigid()->bodies()[0].position.x, 6.0);
    MALLOY_CHECK_EQ(run.worlds().rigid()->bodies()[1].mass, 7.0);
    MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), 10).back());
    // A refused value in the middle of it changes nothing and ends nothing.
    MALLOY_CHECK_FALSE(run.change(Set{2, "px", {std::nan(""), 0, 4}}, "drag").empty());
    for (int i = 1; i <= 5; ++i) // the run goes on as the drag does
    {
        run.step();
        MALLOY_CHECK_TRUE(run.change(Set{2, "px", {6 + i * 0.1, 0, 4}}, "drag").empty());
        MALLOY_CHECK_TRUE(run.change(Set{2, "px", {6 + i * 0.1, 0, 5}}, "drag").empty());
    }
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{7});
    run.undo();
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{1});
    MALLOY_CHECK_EQ(run.tick(), std::uint64_t{10});
    run.redo();
    MALLOY_CHECK_EQ(run.tick(), std::uint64_t{15});
    MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), 15).back());
    run.undo();
    run.undo();
    MALLOY_CHECK_TRUE(bits(run.worlds()) == before);

    // Pushes add up, so each of them stays.
    run.change(Push{2, {1, 0, 0}, {}}, "push");
    run.change(Push{2, {1, 0, 0}, {}}, "push");
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2});
    run.undo();
    MALLOY_CHECK_TRUE(run.changes().empty());

    // Also when it is the first there is.
    Timeline fresh = begun(busy(ScenarioType::Rigid3D));
    fresh.change(Set{2, "mass", {2}}, "2 mass");
    fresh.change(Set{2, "mass", {3}}, "2 mass");
    MALLOY_CHECK_EQ(fresh.changes().size(), std::size_t{1});

    // Another object, another field of it, or a push is a line of its own.
    run.change(Set{2, "mass", {2}}, "one");
    run.change(Set{3, "mass", {2}}, "one");
    run.change(Set{3, "px", {5, 5, 5}}, "one");
    run.change(Push{3, {1, 0, 0}, {}}, "one");
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{4});
    run.change({Set{3, "px", {5, 5, 6}}, Push{3, {2, 0, 0}, {}}}, "one");
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{6});
    run.undo();
    MALLOY_CHECK_TRUE(run.changes().empty());
    run.change(Set{2, "mass", {2}});
    run.change(Set{2, "px", {5, 0, 4}}, "two");
    run.change({Set{2, "mass", {3}}, Set{2, "px", {6, 0, 4}}},
               "two"); // not the line before the field
    run.undo();
    MALLOY_CHECK_TRUE(run.changes().size() == 1 && run.worlds().rigid()->bodies()[0].mass == 2.0);
    run.undo();

    // A drag works from what was there before it, also through no turn at all.
    MALLOY_CHECK_TRUE(run.change(Set{2, "turn", {0, 1, 0, 0.5}}).empty());
    for (const double angle : {0.2, 0.0, -0.1, 1.0})
    {
        MALLOY_CHECK_TRUE(run.change(Set{2, "turn", {1, 0, 0, angle}}, "2 turn").empty());
    }
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2});
    MALLOY_CHECK_NEAR(run.worlds().rigid()->bodies()[0].orientation.v.x, std::sin(0.5), 1e-15);
    MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of(run.record(), run.tick()).back());
    run.undo();
    run.undo();

    // It is one line too where the copy of this tick would have been given up, and in a
    // run that was opened again.
    Timeline many = begun(busy(ScenarioType::NBody3D));
    for (std::uint64_t tick = 0; tick <= 20; ++tick)
    {
        many.go_to(tick);
        many.change(Push{3, {0.01, 0, 0}, {}});
    }
    Timeline opened = begun(Record{many.start(), {many.changes().front()}});
    many.go_to(3);
    for (int i = 1; i <= 50; ++i)
    {
        MALLOY_CHECK_TRUE(many.change(Set{2, "mass", {i * 1.0}}, "mass").empty());
        MALLOY_CHECK_TRUE(opened.change(Set{2, "mass", {i * 1.0}}, "mass").empty());
    }
    MALLOY_CHECK_TRUE(many.changes().size() == 5 && opened.changes().size() == 2);
    // And where a name was put back at this tick.
    Timeline renamed = begun(busy(ScenarioType::NBody3D));
    renamed.go_to(50);
    renamed.change(Set{2, "mass", {3}});
    renamed.go_to(100);
    renamed.change(SetName{2, "Ann"});
    renamed.undo();
    renamed.undo();
    renamed.redo();
    renamed.go_to(100);
    renamed.redo();
    for (int i = 1; i <= 5; ++i)
    {
        MALLOY_CHECK_TRUE(renamed.change(Set{2, "mass", {i * 1.0}}, "2 mass").empty());
    }
    MALLOY_CHECK_EQ(renamed.changes().size(), std::size_t{3});
    opened.undo(); // and it does not join the group that was there
    MALLOY_CHECK_EQ(opened.changes().size(), std::size_t{1});

    // Leaving a field, going somewhere or naming none ends the step.
    run.change(Set{2, "mass", {2}}, "mass");
    run.end_field();
    run.change(Set{2, "mass", {3}}, "mass");
    run.go_to(run.tick());
    run.change(Set{2, "mass", {4}}, "mass");
    run.step();
    run.go_near(run.tick() - 1);
    run.change(Set{2, "mass", {4.5}}, "mass");
    run.change(Set{2, "mass", {5}});
    run.change(Set{2, "mass", {6}});
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{6});
    run.undo();
    MALLOY_CHECK_EQ(run.worlds().rigid()->bodies()[0].mass, 5.0);
    return 0;
}

int test_groups_and_numbers()
{
    Timeline run = begun(busy(ScenarioType::Springs3D));
    run.go_to(5);
    const Id node = run.new_id();
    const Id spring = run.new_id();
    MALLOY_CHECK_TRUE(node == 7 && spring == 8);
    const Object bead = made(ObjectKind::SpringNode3, {{"px", {0, 2, 0}}});
    const auto link = [&](Id from, double stiffness)
    {
        return Thing{spring, "",
                     made(ObjectKind::Spring, {{"a", {static_cast<double>(from)}},
                                               {"b", {1}},
                                               {"rest_length", {2}},
                                               {"stiffness", {stiffness}}})};
    };

    // All or none: the second is refused, so the first is not there either.
    const Bits before = bits(run.worlds());
    const std::vector<Problem> found =
        run.change({Add{{node, "Bead", bead}}, Add{link(node, 1e15)}});
    MALLOY_CHECK_FALSE(found.empty());
    MALLOY_CHECK_TRUE(bits(run.worlds()) == before && run.changes().empty() && !run.can_undo());
    MALLOY_CHECK_TRUE(run.change({Add{{node, "Bead", bead}}, Add{link(node, 5)}}).empty());
    MALLOY_CHECK_TRUE(run.worlds().has(node) && run.worlds().has(spring) &&
                      run.label(node) == "Bead");
    MALLOY_CHECK_EQ(run.changes()[0].group, run.changes()[1].group);

    // A problem is about the object by the name it was about to get.
    const Id odd = run.new_id();
    Object massless = bead;
    malloy::scenario::values_of(massless, "mass")[0] = 0;
    MALLOY_CHECK_EQ(first(run.change(Add{{odd, "Ghost", massless}})),
                    std::string{"Ghost: mass must be above 0"});
    MALLOY_CHECK_EQ(first(run.change(Set{1, "mass", {0}})),
                    std::string{"Left bead: mass must be above 0"});

    // Nothing takes a number that was given before, in any future.
    MALLOY_CHECK_FALSE(run.change(Add{{node, "", bead}}).empty());
    MALLOY_CHECK_FALSE(run.change(Add{{50, "", bead}}).empty());
    MALLOY_CHECK_FALSE(run.change(Add{{no_id, "", bead}}).empty());
    run.undo();
    MALLOY_CHECK_FALSE(run.worlds().has(node) || run.worlds().has(spring));
    MALLOY_CHECK_FALSE(run.change(Add{{node, "", bead}}).empty());
    MALLOY_CHECK_TRUE(run.can_redo()); // a refused change drops nothing
    MALLOY_CHECK_FALSE(
        run.change({Add{{odd, "", bead}}, Remove{odd}, Add{{odd, "", bead}}}).empty());
    Id last = no_id;
    MALLOY_CHECK_TRUE(run.add(bead, "Later", &last).empty());
    MALLOY_CHECK_TRUE(last == 10 && run.record().start.last_id == 10);
    MALLOY_CHECK_FALSE(run.can_redo());

    // A node goes with its springs, and one undo brings all of them back.
    const Bits whole = bits(run.worlds());
    MALLOY_CHECK_TRUE(run.remove(2).empty());
    MALLOY_CHECK_TRUE(run.worlds().count(EntityKind::Spring) == 0 && !run.worlds().has(2));
    MALLOY_CHECK_EQ(run.label(2), std::string{"Right bead"}); // the list still speaks of it
    MALLOY_CHECK_EQ(run.label(4), std::string{"Spring 4"});
    MALLOY_CHECK_EQ(first(run.remove(2)), std::string{"Right bead: is not there"});
    run.undo();
    MALLOY_CHECK_TRUE(bits(run.worlds()) == whole);

    // A name in a group goes and comes with the rest of it, whichever is first.
    for (const bool name_first : {false, true})
    {
        const Bits apart = bits(run.worlds());
        std::vector<Change> both{Set{1, "mass", {2}}, SetName{1, "Anchor"}};
        if (name_first)
        {
            std::swap(both[0], both[1]);
        }
        MALLOY_CHECK_TRUE(run.change(both).empty());
        const Bits together = bits(run.worlds());
        run.undo();
        MALLOY_CHECK_TRUE(bits(run.worlds()) == apart && run.label(1) == "Left bead");
        run.redo();
        MALLOY_CHECK_TRUE(bits(run.worlds()) == together && run.label(1) == "Anchor");
        run.undo();
    }

    // A group that only ends in a name has a place in time all the same.
    Timeline apart = begun(busy(ScenarioType::NBody3D));
    apart.go_to(5);
    apart.change({Set{2, "mass", {2}}, SetName{2, "Ann"}});
    apart.undo();
    apart.go_to(1);
    apart.redo();
    MALLOY_CHECK_EQ(apart.tick(), std::uint64_t{5});

    // The numbers run out without one being given twice.
    Scene full = busy(ScenarioType::NBody3D);
    full.last_id = max_id - 1;
    Timeline end = begun(full);
    MALLOY_CHECK_EQ(end.new_id(), max_id);
    MALLOY_CHECK_EQ(end.new_id(), no_id);
    MALLOY_CHECK_FALSE(end.add(made(ObjectKind::Body3, {})).empty());
    return 0;
}

int test_names_move_no_clock()
{
    Timeline run = begun(busy(ScenarioType::NBody3D));
    run.go_to(30);
    run.change(SetName{3, "Comet"}, "name 3");
    run.step();
    run.change(SetName{3, "Comet Ann"}, "name 3");
    run.go_to(50);
    const Bits here = bits(run.worlds());
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2});
    run.undo();
    MALLOY_CHECK_TRUE(run.tick() == 50 && bits(run.worlds()) == here && run.reached() == 50);
    MALLOY_CHECK_TRUE(run.label(3) == "Body 3" && !run.names().contains(3));
    run.redo();
    MALLOY_CHECK_TRUE(run.tick() == 50 && run.label(3) == "Comet Ann");
    MALLOY_CHECK_EQ(run.done(), std::size_t{2});
    run.go_to(30);
    MALLOY_CHECK_EQ(run.label(3), std::string{"Comet"});
    run.undo(); // the one made and the one ahead
    MALLOY_CHECK_TRUE(run.tick() == 30 && run.label(3) == "Body 3" && run.changes().empty());
    run.redo();
    MALLOY_CHECK_TRUE(run.label(3) == "Comet" && run.done() == 1);
    run.go_to(40);
    MALLOY_CHECK_EQ(run.label(3), std::string{"Comet Ann"});
    MALLOY_CHECK_TRUE(run.change(SetName{3, ""}).empty());
    MALLOY_CHECK_EQ(run.label(3), std::string{"Body 3"});
    return 0;
}

int test_now()
{
    for (const ScenarioType type : sciences)
    {
        Timeline run = changed_run(type);
        Scene now = run.now();
        MALLOY_CHECK_TRUE(problems(now).empty());
        MALLOY_CHECK_EQ(now.last_id, run.start().last_id);
        MALLOY_CHECK_EQ(find(now, 2)->name, std::string{"Heavy"});
        MALLOY_CHECK_TRUE(find(now, 1) == nullptr);
        MALLOY_CHECK_TRUE(now.units == Units::None);
        now.units = Units::SI;
        Timeline next = begun(now);
        MALLOY_CHECK_TRUE(next.tick() == 0 && next.changes().empty() && !next.unsaved());
        MALLOY_CHECK_TRUE(next.now().units == Units::SI);
        for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
        {
            MALLOY_CHECK_TRUE(next.worlds().ids(kind) == run.worlds().ids(kind));
            for (const Id id : run.worlds().ids(kind))
            {
                MALLOY_CHECK_TRUE(alike(*next.worlds().object(id), *run.worlds().object(id)));
            }
        }
    }
    // The length of a run in a file is the file's, and a run does not stop at it.
    Scene scene = busy(ScenarioType::NBody3D);
    scene.science.settings.steps = 3;
    scene.science.settings.output_every = 7;
    scene.name = "Three";
    scene.notes = "Bodies";
    Timeline run = begun(scene);
    MALLOY_CHECK_TRUE(run.go_to(10) == StepStatus::Ok);
    const Scene later = run.now();
    MALLOY_CHECK_TRUE(later.science.settings.steps == 3 &&
                      later.science.settings.output_every == 7);
    MALLOY_CHECK_TRUE(later.name == "Three" && later.notes == "Bodies");
    return 0;
}

int test_saved_marks()
{
    Timeline run = begun(busy(ScenarioType::Charges3D));
    MALLOY_CHECK_FALSE(run.unsaved());
    run.go_to(5);
    MALLOY_CHECK_FALSE(run.unsaved());
    run.change(Set{1, "mass", {2}}, "mass");
    run.mark_saved();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.change(Set{1, "mass", {3}}, "mass"); // saving ended the step
    MALLOY_CHECK_TRUE(run.unsaved() && run.changes().size() == 2);
    run.undo();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.undo();
    MALLOY_CHECK_TRUE(run.unsaved());
    run.redo();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.undo();
    run.change(Set{1, "mass", {2}}); // the same text is not the same list
    MALLOY_CHECK_TRUE(run.unsaved());
    // A future that replaced the one after the saved list leaves the list as it was.
    run.mark_saved();
    run.go_to(9);
    run.change(Set{1, "mass", {3}});
    run.go_to(7);
    run.change(Set{1, "mass", {4}});
    run.undo();
    MALLOY_CHECK_FALSE(run.unsaved());
    Timeline again = begun(run.record());
    MALLOY_CHECK_FALSE(again.unsaved());
    again.undo();
    MALLOY_CHECK_TRUE(again.unsaved());
    return 0;
}

// A record that came from somewhere else.
int test_records_from_outside()
{
    const Timeline run = changed_run(ScenarioType::Springs3D);
    Record bad = run.record();
    std::swap(bad.changes[0], bad.changes[2]);
    MALLOY_CHECK_EQ(first(Timeline::begin(bad).problems),
                    std::string{"the changes are not in the order they were made in"});
    bad = run.record();
    std::swap(bad.changes[0], bad.changes[1]);
    MALLOY_CHECK_FALSE(Timeline::begin(bad).run.has_value());
    bad = run.record();
    bad.changes[3].group = 99;
    MALLOY_CHECK_FALSE(Timeline::begin(bad).run.has_value());
    bad = run.record();
    bad.changes.back().tick = 1;
    MALLOY_CHECK_FALSE(Timeline::begin(bad).run.has_value());
    bad = run.record();
    bad.changes.back().group = ~std::uint64_t{0};
    MALLOY_CHECK_FALSE(Timeline::begin(bad).run.has_value());
    bad = run.record();
    malloy::scenario::values_of(bad.start.things[0].object, "mass")[0] = -1.0;
    MALLOY_CHECK_EQ(first(Timeline::begin(bad).problems),
                    std::string{"Left bead: mass must be above 0"});
    bad = run.record();
    for (const Id id : {Id{1}, no_id, bad.start.science.id, bad.start.last_id + 1})
    {
        bad = run.record();
        std::get<Add>(bad.changes[2].change).thing.id = id;
        MALLOY_CHECK_EQ(first(Timeline::begin(bad).problems),
                        std::string{"Added: is added without a number of its own"});
        MALLOY_CHECK_EQ(Timeline::begin(bad).problems.front().id, id);
    }

    // Undo works on a record that was saved, groups and all.
    Timeline again = begun(run.record());
    again.go_to(120);
    MALLOY_CHECK_TRUE(bits(again.worlds()) == bits(run.worlds()));
    again.undo();
    again.undo();
    MALLOY_CHECK_EQ(again.tick(), std::uint64_t{80});
    MALLOY_CHECK_EQ(again.changes().size(), std::size_t{4});

    // A change that this program does not take is skipped and said, once, whichever way
    // it is reached.
    bad = run.record();
    std::get<Set>(bad.changes[0].change).values = {-1.0};
    Timeline odd = begun(bad);
    MALLOY_CHECK_FALSE(odd.refused().has_value());
    for (int i = 0; i < 3; ++i)
    {
        odd.go_to(120);
        MALLOY_CHECK_TRUE(odd.refused().has_value() && odd.refused()->change == 0);
        MALLOY_CHECK_TRUE(odd.refusal(0) != nullptr &&
                          odd.refusal(0)->reason == odd.refused()->problem.reason);
        MALLOY_CHECK_EQ(describe(odd.refused()->problem),
                        std::string{"Right bead: mass must be above 0"});
        odd.go_to(0);
    }
    while (odd.can_undo())
    {
        odd.undo();
    }
    MALLOY_CHECK_FALSE(odd.refused().has_value());

    // A name that is not taken is not given either, whichever way the run comes by. Of
    // two that are refused the first is said, and a new future has neither.
    Record names{busy(ScenarioType::NBody3D),
                 {{5, 1, SetName{1, "bad\nname"}},
                  {5, 2, SetName{44, "Ghost"}},
                  {20, 3, Set{2, "mass", {3}}}}};
    Timeline named = begun(names);
    named.go_to(30);
    for (const std::uint64_t tick : {25, 30, 5, 30})
    {
        named.go_to(tick);
        MALLOY_CHECK_TRUE(named.label(1) == "Star" && !named.names().contains(44));
        MALLOY_CHECK_TRUE(problems(named.now()).empty() && named.refused()->change == 0);
    }
    named.undo();
    named.undo();
    named.undo();
    MALLOY_CHECK_FALSE(named.refused().has_value());
    named.redo();
    MALLOY_CHECK_TRUE(named.refused().has_value() && named.label(1) == "Star");
    named.go_to(2);
    named.change(Set{2, "mass", {3}});
    MALLOY_CHECK_FALSE(named.refused().has_value());

    // Going to a change that is never reached ends at the step that fails.
    Timeline stuck =
        begun(Record{busy(ScenarioType::Charges3D),
                     {{2, 1, SetSetting{4, "coulomb", {1e305}}}, {9, 2, Set{1, "mass", {2}}}}});
    stuck.undo();
    stuck.redo();
    MALLOY_CHECK_EQ(stuck.tick(), std::uint64_t{2});

    // At tick 0 as well.
    bad.changes = {{0, 1, Set{1, "mass", {5}}}};
    Timeline early = begun(bad);
    MALLOY_CHECK_TRUE(early.done() == 1 && early.worlds().springs()->bodies()[0].mass == 5.0);
    early.undo();
    MALLOY_CHECK_TRUE(early.tick() == 0 && early.worlds().springs()->bodies()[0].mass == 1.0);
    return 0;
}

// A step that fails leaves the run where it was, and what led there can be undone.
int test_a_step_that_fails()
{
    Timeline run = begun(busy(ScenarioType::Charges3D));
    run.go_to(10);
    // A charge that is pushed this hard has no usable speed after one step.
    MALLOY_CHECK_TRUE(run.change(setting(run.worlds(), "coulomb", {1e305})).empty());
    const Bits stuck = bits(run.worlds());
    MALLOY_CHECK_FALSE(run.step().ok());
    MALLOY_CHECK_TRUE(run.go_to(1000) == StepStatus::InvalidState);
    MALLOY_CHECK_TRUE(run.tick() == 10 && run.reached() == 10 && bits(run.worlds()) == stuck);
    run.undo();
    MALLOY_CHECK_EQ(run.tick(), std::uint64_t{10});
    MALLOY_CHECK_TRUE(run.go_to(50) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(bits(run.worlds()) == all_of({busy(ScenarioType::Charges3D), {}}, 50).back());
    return 0;
}

// A car keeps to its road, whatever a hand asks for.
int test_moving_cars()
{
    Scene scene = blank_scene(ScenarioType::Cars);
    Id up{no_id};
    for (const double grade : {0.0, 0.3})
    {
        up = add(scene, made(ObjectKind::Stretch, {{"length", {100.0}}, {"grade", {grade}}}));
    }
    const Id car =
        add(scene, made(ObjectKind::Car, {{"position", {120.0}}, {"velocity", {5.0}}}));
    Timeline run = begun(scene);
    MALLOY_CHECK_FALSE(motion_of(run.worlds(), up).has_value());

    const double slope = std::sqrt(1.09);
    const Motion now = motion_of(run.worlds(), car).value();
    MALLOY_CHECK_NEAR(now.position.x, 100.0 + 20.0 / slope, 1e-12);
    MALLOY_CHECK_NEAR(now.position.z, 6.0 / slope, 1e-12);
    MALLOY_CHECK_NEAR(now.velocity.z / now.velocity.x, 0.3, 1e-12);

    // To the side and into the air it goes nowhere, and along x as far as the hand.
    const Set put = put_at(run.worlds(), car, now.position + Vec3{10.0, 4.0, 7.0});
    MALLOY_CHECK_TRUE(run.change(put).empty());
    const Motion there = motion_of(run.worlds(), car).value();
    MALLOY_CHECK_NEAR(there.position.x, now.position.x + 10.0, 1e-12);
    MALLOY_CHECK_NEAR(there.position.z, now.position.z + 3.0, 1e-12);

    // Thrown with some x, it has the speed along the slope whose x that is.
    const Throw back = throw_at(run.worlds(), car, there, Vec3{-2.0, 1.0, 9.0});
    MALLOY_CHECK_TRUE(run.change(back.change).empty());
    MALLOY_CHECK_NEAR(back.speed, 2.0 * slope, 1e-12);
    MALLOY_CHECK_NEAR(motion_of(run.worlds(), car)->velocity.x, -2.0, 1e-12);
    Forecast forecast(run.worlds(), std::nullopt, car, 50);
    while (forecast.step())
    {
    }
    run.go_to(50);
    MALLOY_CHECK_TRUE(motion_of(run.worlds(), car)->position.x == forecast.path().back().x);
    return 0;
}

// What a forecast says is what the run does, with a throw first and without one.
int test_forecasts()
{
    for (const ScenarioType type : types_3d)
    {
        for (const bool thrown : {false, true})
        {
            Timeline run = begun(Record{busy(type), {}});
            run.go_to(30); // in the middle of whatever a world keeps from step to step
            const auto now = motion_of(run.worlds(), 2);
            MALLOY_CHECK_TRUE(now.has_value());
            const Vec3 wanted{0.75, -1.5, 0.25};
            const Throw to = throw_at(run.worlds(), 2, *now, wanted);
            MALLOY_CHECK_NEAR(to.speed, std::sqrt(0.5625 + 2.25 + 0.0625), 1e-15);
            const std::optional<Change> first =
                thrown ? std::optional<Change>{to.change} : std::nullopt;
            const std::vector<std::uint64_t> before = bits(run.worlds());

            Forecast forecast(run.worlds(), first, 2, 90);
            while (forecast.step())
            {
            }
            MALLOY_CHECK_TRUE(bits(run.worlds()) == before);
            MALLOY_CHECK_EQ(forecast.path().size(), std::size_t{91});
            MALLOY_CHECK_FALSE(forecast.step());

            if (first)
            {
                MALLOY_CHECK_TRUE(run.change(*first).empty());
                const Vec3 after = motion_of(run.worlds(), 2)->velocity;
                MALLOY_CHECK_TRUE(malloy::math::length(after - wanted) < 1e-14);
            }
            for (const Vec3& place : forecast.path())
            {
                const Vec3 there = motion_of(run.worlds(), 2)->position;
                MALLOY_CHECK_TRUE(there.x == place.x && there.y == place.y && there.z == place.z);
                run.step();
            }
        }
    }

    // A long one keeps every so many steps, with its last place the last step.
    Timeline run = begun(busy(ScenarioType::NBody3D));
    Forecast forecast(run.worlds(), std::nullopt, 2, 5000);
    int steps = 0;
    while (forecast.step())
    {
        ++steps;
    }
    MALLOY_CHECK_EQ(steps, 5000);
    MALLOY_CHECK_TRUE(forecast.path().size() <= 601);
    run.go_to(5000);
    MALLOY_CHECK_TRUE(motion_of(run.worlds(), 2)->position.x == forecast.path().back().x);

    // None of what does not move by itself, and none after a change that is refused.
    MALLOY_CHECK_FALSE(motion_of(run.worlds(), run.worlds().science()).has_value());
    MALLOY_CHECK_FALSE(motion_of(run.worlds(), 99).has_value());
    Timeline springs = begun(busy(ScenarioType::Springs3D));
    MALLOY_CHECK_FALSE(motion_of(springs.worlds(), 4).has_value());
    Forecast refused(run.worlds(), Change{Set{2, "mass", {-1.0}}}, 2, 10);
    MALLOY_CHECK_TRUE(refused.path().empty());
    MALLOY_CHECK_FALSE(refused.step());

    // The arrow and the velocity are one thing.
    const Motion moving{{1.0, 2.0, 3.0}, {0.5, 0.0, -0.25}, 2.0};
    const Vec3 tip = straight_on(moving, 4.0);
    MALLOY_CHECK_TRUE(tip.x == 3.0 && tip.y == 2.0 && tip.z == 2.0);
    const Vec3 back = velocity_to(moving, tip, 4.0);
    MALLOY_CHECK_TRUE(back.x == 0.5 && back.y == 0.0 && back.z == -0.25);
    return 0;
}
} // namespace

int timeline_tests()
{
    return test_a_record_is_the_run() != 0 || test_undo_and_redo() != 0 ||
                   test_undo_after_going_back() != 0 || test_a_new_future() != 0 ||
                   test_copies() != 0 || test_near_and_again() != 0 || test_an_opened_run() != 0 ||
                   test_words() != 0 || test_labels() != 0 || test_fields() != 0 ||
                   test_groups_and_numbers() != 0 || test_names_move_no_clock() != 0 ||
                   test_now() != 0 || test_saved_marks() != 0 || test_records_from_outside() != 0 ||
                   test_a_step_that_fails() != 0 || test_forecasts() != 0 || test_moving_cars() != 0
               ? 1
               : 0;
}
