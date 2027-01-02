#include <test_check.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scene/starts.hpp>

#include "hands.hpp"
#include "headless.hpp"
#include "picture.hpp"
#include "playback.hpp"
#include "taps.hpp"

// The run as the window has it (issue #81), driven without one: whatever is pressed,
// and however far it is taken back, the state at a step is the state a plain loop of
// the scenario reaches.
namespace
{
namespace run = malloy::scenario;
using viewer::Playback;
using viewer::RunState;

const std::string scenario_dir = MALLOY_SCENARIO_DIR;

std::ostream& operator<<(std::ostream& out, RunState state)
{
    return out << viewer::state_text(state);
}

run::Scenario load(const std::string& file)
{
    run::LoadResult r = run::load_scenario_file(scenario_dir + "/" + file);
    if (!r.ok())
    {
        std::cerr << file << ": " << r.error << '\n';
    }
    return std::move(r.scenario);
}

run::Scenario parsed(const std::string& text)
{
    std::istringstream in(text);
    run::ScenarioParseResult r = run::parse_scenario(in);
    if (!r.ok)
    {
        std::cerr << "a test scenario did not parse: " << r.error << '\n';
    }
    return std::move(r.scenario);
}

// The state a front end can show, bit for bit: every body, and every readout.
template <typename Body>
std::string bytes_of(const std::vector<Body>& bodies)
{
    static_assert(std::is_trivially_copyable_v<Body>);
    std::string out(bodies.size() * sizeof(Body), '\0');
    if (!bodies.empty())
    {
        std::memcpy(out.data(), bodies.data(), out.size());
    }
    return out;
}

template <typename World>
std::string state_of(const World& world)
{
    std::string bodies;
    if constexpr (requires { world.bodies(); })
    {
        bodies = bytes_of(world.bodies());
    }
    else if constexpr (requires { world.particles(); })
    {
        bodies = bytes_of(world.particles());
    }
    else if constexpr (requires { world.cars(); })
    {
        bodies = bytes_of(world.cars());
    }
    else
    {
        for (const auto& vessel : world.vessels())
        {
            bodies += run::format_exact(vessel.level) + ' ';
        }
        for (const auto& pipe : world.pipes())
        {
            bodies += run::format_exact(pipe.flow) + ' ';
        }
    }
    return bodies + run::copy_text(run::quantities(run::readout(world)));
}

// The same of the run, whichever world it has.
std::string state_of(const Playback& r)
{
    return viewer::with_world(r.worlds(), [](const auto& world) { return state_of(world); });
}

Playback begun(const run::Scenario& scenario, std::optional<std::uint64_t> stop_at = std::nullopt,
               double now = 0.0)
{
    Playback::Begun b = Playback::begin(scenario, stop_at, now);
    if (!b.run)
    {
        std::cerr << "a test scenario did not begin: " << b.problem << '\n';
    }
    return std::move(b.run).value();
}

// Advances one synthetic frame at a time until `done`.
void play_until(Playback& r, double& now, const std::function<bool()>& done)
{
    for (int frame = 0; frame < 100000 && !done(); ++frame)
    {
        now += 1.0 / 60.0;
        r.advance(now, std::nullopt);
    }
}

// A run that is stepped, played, paused, sped up, slowed down, taken back and ahead
// passes through the states of an uninterrupted loop.
template <typename World>
int check_same_states(const std::string& file, World (*make)(const run::Scenario&))
{
    const run::Scenario scenario = load(file);
    const std::uint64_t end = static_cast<std::uint64_t>(scenario.steps);
    MALLOY_CHECK_TRUE(end > 600);

    // The reference: no viewer code, and no scene either.
    World plain = make(scenario);
    std::vector<std::string> states{state_of(plain)};
    for (std::uint64_t tick = 1; tick <= end; ++tick)
    {
        MALLOY_CHECK_TRUE(plain.step().ok());
        // Every state early on, then the last one: enough to compare, without
        // keeping thousands of copies of the larger templates.
        if (tick <= 600 || tick == end)
        {
            states.push_back(state_of(plain));
        }
    }

    double now = 3.5;
    Playback r = begun(scenario, std::nullopt, now);
    MALLOY_CHECK_EQ(r.state(), RunState::Ready);
    MALLOY_CHECK_TRUE(state_of(r) == states[0]);

    // Three single steps, play at 2x, pause, a long wait, slower.
    for (std::uint64_t tick = 1; tick <= 3; ++tick)
    {
        MALLOY_CHECK_TRUE(r.step(now));
        MALLOY_CHECK_EQ(r.tick(), tick);
        MALLOY_CHECK_TRUE(state_of(r) == states[tick]);
    }
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    r.set_speed_exponent(1, now);
    r.play(now);
    MALLOY_CHECK_EQ(r.state(), RunState::Running);
    MALLOY_CHECK_FALSE(r.step(now)); // refused while it plays
    play_until(r, now, [&] { return r.tick() >= 150; });
    r.pause(now);
    const std::uint64_t held = r.tick();
    MALLOY_CHECK_TRUE(held >= 150 && held < 560);
    now += 1000.0;
    r.advance(now, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), held); // paused time is not made up
    MALLOY_CHECK_TRUE(state_of(r) == states[held]);
    r.play(now);
    r.advance(now, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), held); // nor repaid on play
    r.set_speed_exponent(-2, now);
    play_until(r, now, [&] { return r.tick() >= held + 20; });
    r.pause(now);
    MALLOY_CHECK_TRUE(r.tick() < 600);
    MALLOY_CHECK_TRUE(state_of(r) == states[r.tick()]);

    // Back to a moment between two kept ones, ahead past what was reached, and to the
    // start: each is the same state as when it was first come to.
    for (const std::uint64_t tick : {std::uint64_t{97}, std::uint64_t{580}, std::uint64_t{1},
                                     std::uint64_t{333}, std::uint64_t{0}, std::uint64_t{0}})
    {
        r.go_to(tick, now);
        play_until(r, now, [&] { return r.state() != RunState::Going; });
        MALLOY_CHECK_EQ(r.tick(), tick);
        MALLOY_CHECK_TRUE(state_of(r) == states[tick]);
        MALLOY_CHECK_EQ(r.state(), tick == 0 ? RunState::Ready : RunState::Paused);
        MALLOY_CHECK_EQ(r.speed_exponent(), -2);
    }

    // To the end, by way of every kind of control again.
    r.step(now);
    r.set_speed_exponent(6, now);
    r.play(now);
    play_until(r, now, [&] { return r.state() != RunState::Running; });
    MALLOY_CHECK_EQ(r.state(), RunState::Finished);
    MALLOY_CHECK_EQ(r.tick(), end);
    MALLOY_CHECK_EQ(r.end(), end);
    MALLOY_CHECK_TRUE(state_of(r) == states.back());

    // The plots end at the last tick, and hold its readout.
    const run::History& h = r.history();
    MALLOY_CHECK_EQ(h.ticks().front(), std::uint64_t{0});
    MALLOY_CHECK_EQ(h.ticks().back(), end);
    MALLOY_CHECK_EQ(h.channels().front().label, std::string{"Total energy"});
    MALLOY_CHECK_TRUE(h.channels().front().values.back() == run::readout(plain).energy);

    // The end of the file is not the end of the world: playing goes on past it.
    MALLOY_CHECK_TRUE(plain.step().ok());
    r.set_speed_exponent(0, now);
    MALLOY_CHECK_TRUE(r.step(now));
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    MALLOY_CHECK_TRUE(state_of(r) == state_of(plain));
    MALLOY_CHECK_TRUE(r.end() > end + 1);
    return 0;
}

int test_same_states()
{
    if (check_same_states("inclined_orbits.scn", run::make_nbody3d_world) != 0 ||
        check_same_states("particle_collision3d.scn", run::make_particle3d_world) != 0 ||
        check_same_states("box_sphere_collision.scn", run::make_rigid3d_world) != 0 ||
        check_same_states("spring_tetrahedron.scn", run::make_spring3d_world) != 0 ||
        check_same_states("magnetic_helix.scn", run::make_charge3d_world) != 0)
    {
        return 1;
    }
    return 0;
}

// Two things bodies() does not hold, and going back must still restore: the thermal
// walls' generator and the rigid solver's warm start.
int test_going_back_restores_hidden_state()
{
    const run::Scenario gas = parsed("type particles3d\ndt 0.01\nsteps 900\noutput_every 0\n"
                                     "bounds3 -1 -1 -1 1 1.5 1\nwall_temperature min_x 2.0\n"
                                     "wall_temperature max_y 0.5\nseed 18446744073709551615\n"
                                     "lattice3 2 3 2 1.0 0.05 1.0\n");
    const auto run_to = [](Playback& r, std::uint64_t tick) {
        while (r.tick() < tick && r.step(0.0))
        {
        }
        return state_of(r);
    };
    Playback g = begun(gas);
    const std::uint64_t seeded = g.worlds().particles()->random_state();
    run_to(g, 411);
    const std::uint64_t drawn = g.worlds().particles()->random_state();
    const std::string first = run_to(g, 900);
    MALLOY_CHECK_TRUE(drawn != seeded); // it did draw
    g.go_to(411, 0.0);
    double now = 0.0;
    play_until(g, now, [&] { return g.state() != RunState::Going; });
    MALLOY_CHECK_EQ(g.worlds().particles()->random_state(), drawn);
    MALLOY_CHECK_TRUE(run_to(g, 900) == first);
    g.go_to(0, 0.0);
    MALLOY_CHECK_EQ(g.worlds().particles()->random_state(), seeded);
    MALLOY_CHECK_TRUE(run_to(g, 900) == first);

    Playback b = begun(load("box_stack.scn"));
    const std::string settled = run_to(b, 800);
    MALLOY_CHECK_FALSE(b.worlds().rigid()->warm_contacts().empty());
    b.go_to(0, 0.0);
    MALLOY_CHECK_TRUE(b.worlds().rigid()->warm_contacts().empty());
    MALLOY_CHECK_TRUE(run_to(b, 800) == settled);
    return 0;
}

// Going somewhere takes as many frames as it takes. It can be called off on the way or
// sent elsewhere, and a run that was playing plays on from there.
int test_going()
{
    double now = 0.0;
    Playback r = begun(load("inclined_orbits.scn"));
    r.play(now);
    r.advance(0.1, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{100});
    r.go_to(9000, 0.1);
    MALLOY_CHECK_EQ(r.state(), RunState::Going);
    MALLOY_CHECK_TRUE(r.going_to() == std::optional<std::uint64_t>{9000});
    MALLOY_CHECK_FALSE(r.can_step());
    MALLOY_CHECK_FALSE(r.step(0.1));
    r.advance(0.2, 0.0); // no time at all: one step, so that it always gets there
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{101});
    r.go_to(50, 0.2); // somebody is still dragging
    now = 0.2;
    play_until(r, now, [&] { return r.state() != RunState::Going; });
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{50});
    MALLOY_CHECK_EQ(r.state(), RunState::Running);
    r.advance(now + 0.0105, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{60}); // and no step for the time on the way

    r.go_to(9000, now);
    r.advance(now, 0.0);
    r.pause(now);
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    MALLOY_CHECK_FALSE(r.going_to().has_value());
    const std::uint64_t stopped = r.tick();
    r.advance(now + 5.0, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), stopped);

    // To where it is: there at once, and it stays as it was.
    r.go_to(stopped, now);
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    // To the end of the scene, which is where a playing run stops too.
    r.play(now);
    r.go_to(12000, now);
    play_until(r, now, [&] { return r.state() != RunState::Going; });
    MALLOY_CHECK_EQ(r.state(), RunState::Finished);
    // From the end, play goes on.
    r.play(now);
    r.advance(now + 0.0105, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{12010});
    MALLOY_CHECK_FALSE(r.stop().has_value());

    // The time line always has a place for now, for what was reached and for a target.
    MALLOY_CHECK_TRUE(r.end() > r.tick());
    r.pause(now);
    r.go_to(3, now);
    MALLOY_CHECK_TRUE(r.end() > r.scene().reached() && r.scene().reached() == 12010);
    return 0;
}

// A body flies out of the range whose square is finite, so a step fails. The run keeps
// the last good state, says why, and goes back from there.
int test_failed_step()
{
    const run::Scenario s = parsed("type nbody3d\ndt 1.0\nsteps 50\noutput_every 1\ng 0\n"
                                   "body3 2.0 1.0 2.0 3.0 0.5 0.0 0.0\n"
                                   "body3 1.0 1.0e154 0.0 0.0 1.0e153 0.0 0.0\n");
    MALLOY_CHECK_TRUE(run::validate(s) == malloy::sim_core::StepStatus::Ok);
    Playback r = begun(s);
    r.play(0.0);
    r.advance(1.5, std::nullopt);
    r.advance(2.5, std::nullopt);
    MALLOY_CHECK_EQ(r.state(), RunState::Running);
    const std::uint64_t before = r.tick();
    double now = 2.5;
    play_until(r, now, [&] { return r.state() != RunState::Running; });
    MALLOY_CHECK_EQ(r.state(), RunState::Failed);
    MALLOY_CHECK_TRUE(r.failure() == malloy::sim_core::StepStatus::InvalidState);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{3}); // 1.3e154 squares, 1.4e154 does not
    MALLOY_CHECK_TRUE(before < 3);

    // The selected body is still the same one in the last good state.
    const malloy::scene::Id first = r.worlds().at({run::EntityKind::Body, 0});
    MALLOY_CHECK_NEAR(r.scene().inspect(first).at(0).components.at(0).value, 2.5, 0.0);

    // Failed holds: nothing goes on from it, and going ahead does not either.
    MALLOY_CHECK_FALSE(r.step(now));
    r.play(now);
    r.advance(now + 5.0, std::nullopt);
    r.go_to(7, now);
    r.advance(now + 6.0, std::nullopt);
    MALLOY_CHECK_EQ(r.state(), RunState::Failed);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{3});
    // Going back leaves it, and the way ahead ends at the same step.
    r.go_to(1, now);
    MALLOY_CHECK_TRUE(r.failure() == malloy::sim_core::StepStatus::Ok);
    play_until(r, now, [&] { return r.state() != RunState::Going; });
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{1});
    r.go_to(7, now);
    r.advance(now, std::nullopt);
    MALLOY_CHECK_EQ(r.state(), RunState::Failed);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{3});
    r.go_to(0, now);
    MALLOY_CHECK_EQ(r.state(), RunState::Ready);
    return 0;
}

// The clock and the samples in the corners the template runs do not reach.
int test_playback_details()
{
    const run::Scenario s = load("inclined_orbits.scn"); // dt 0.001, a sample every 6

    // Play while playing is not a fresh start: the part of a step already waited for
    // is kept.
    Playback twice = begun(s);
    twice.play(0.0);
    twice.advance(0.0008, std::nullopt);
    MALLOY_CHECK_EQ(twice.tick(), std::uint64_t{0});
    twice.play(0.0008);
    twice.advance(0.0012, std::nullopt);
    MALLOY_CHECK_EQ(twice.tick(), std::uint64_t{1});

    // A single step is sampled although no sample is due at step 1, and is not sampled
    // again when it is come to once more.
    Playback stepped = begun(s);
    stepped.step(0.0);
    MALLOY_CHECK_EQ(stepped.history().ticks().back(), std::uint64_t{1});
    for (int i = 0; i < 20; ++i)
    {
        stepped.step(0.0);
    }
    const std::vector<std::uint64_t> known = stepped.history().ticks();
    stepped.go_to(0, 0.0);
    MALLOY_CHECK_TRUE(stepped.history().ticks() == known); // what is ahead stays drawn
    for (int i = 0; i < 20; ++i)
    {
        stepped.step(0.0);
    }
    MALLOY_CHECK_TRUE(stepped.history().ticks() == known);

    // At 64x the pacer's own cap is the one reached, and it too means behind.
    Playback fastest = begun(s);
    fastest.set_speed_exponent(6, 0.0);
    fastest.play(0.0);
    MALLOY_CHECK_EQ(s.steps, 12000);
    fastest.advance(0.18, std::nullopt); // owes 11520 steps, within a cap of 16000
    MALLOY_CHECK_FALSE(fastest.behind(0.2));
    run::Scenario longer = s;
    longer.steps = 40000;
    Playback far = begun(longer);
    far.set_speed_exponent(6, 0.0);
    far.play(0.0);
    far.advance(0.3, std::nullopt); // owes 19200
    MALLOY_CHECK_EQ(far.tick(), std::uint64_t{16000});
    MALLOY_CHECK_TRUE(far.behind(0.4));

    // The readouts are the current step's, before and after a step and a way back.
    const auto same = [](const Playback& r) {
        const std::vector<run::Quantity> fresh = run::quantities(run::readout(*r.worlds().nbody()));
        return run::copy_text(r.readouts()) == run::copy_text(fresh);
    };
    MALLOY_CHECK_TRUE(same(stepped));
    stepped.step(0.0);
    MALLOY_CHECK_TRUE(same(stepped));
    stepped.go_to(0, 0.0);
    MALLOY_CHECK_TRUE(same(stepped));
    return 0;
}

int test_limits()
{
    const run::Scenario s = load("inclined_orbits.scn");

    // --stop-at ends the run early, and never late.
    Playback early = begun(s, 7);
    early.play(0.0);
    early.advance(10.0, std::nullopt);
    MALLOY_CHECK_EQ(early.tick(), std::uint64_t{7});
    MALLOY_CHECK_EQ(early.state(), RunState::Finished);
    MALLOY_CHECK_EQ(early.history().ticks().back(), std::uint64_t{7}); // not a due tick
    const Playback late = begun(s, 1000000);
    MALLOY_CHECK_EQ(late.end(), static_cast<std::uint64_t>(s.steps));

    // No steps at all: at the end from the start, and still a world that can be played.
    run::Scenario still = s;
    still.steps = 0;
    Playback none = begun(still);
    MALLOY_CHECK_EQ(none.state(), RunState::Finished);
    MALLOY_CHECK_TRUE(none.step(0.0));

    // A stall is not repaid: at most a quarter of a second's steps run, and the run
    // says it is behind for half a second.
    Playback stalled = begun(s);
    stalled.play(0.0);
    MALLOY_CHECK_FALSE(stalled.behind(0.0));
    stalled.advance(4.0, std::nullopt);
    MALLOY_CHECK_EQ(stalled.tick(), std::uint64_t{250});
    MALLOY_CHECK_TRUE(stalled.behind(4.4));
    MALLOY_CHECK_FALSE(stalled.behind(4.6));
    stalled.advance(4.0 + 10.4 * 0.001, std::nullopt);
    MALLOY_CHECK_EQ(stalled.tick(), std::uint64_t{260});

    // A frame out of real time stops after the step it is in, and is behind.
    Playback slow = begun(s);
    slow.play(0.0);
    slow.advance(0.2, 0.0);
    MALLOY_CHECK_TRUE(slow.tick() >= 1 && slow.tick() < 200);
    MALLOY_CHECK_TRUE(slow.behind(0.3));

    // Speed is clamped, in words, and scales the steps due.
    slow.set_speed_exponent(99, 0.2);
    MALLOY_CHECK_EQ(slow.speed_exponent(), 6);
    slow.set_speed_exponent(-99, 0.2);
    MALLOY_CHECK_EQ(slow.speed_exponent(), -6);
    slow.set_speed_exponent(0, 0.2);
    MALLOY_CHECK_EQ(slow.speed_text(), std::string{"1 T"});
    slow.set_speed_exponent(6, 0.2);
    MALLOY_CHECK_EQ(slow.speed_text(), std::string{"64 T"});
    slow.set_speed_exponent(-2, 0.2);
    MALLOY_CHECK_EQ(slow.speed_text(), std::string{"1/4 T"});
    MALLOY_CHECK_TRUE(slow.clock_text().empty());

    // With units, long steps are shown at so many minutes, hours or days a second, and the
    // time in words. Short ones, and those without units, at one.
    using malloy::scenario::Units;
    MALLOY_CHECK_EQ(viewer::usual_speed(0.01, Units::SI), 1.0);
    MALLOY_CHECK_EQ(viewer::usual_speed(21600.0, Units::None), 1.0);
    MALLOY_CHECK_EQ(viewer::usual_speed(0.2, Units::SI), 10.0);
    MALLOY_CHECK_EQ(viewer::usual_speed(3600.0, Units::SI), 86400.0);
    MALLOY_CHECK_EQ(viewer::usual_speed(21600.0, Units::SI), 864000.0);
    MALLOY_CHECK_EQ(viewer::usual_speed(1e300, Units::SI), 8.64e7);
    malloy::scene::SceneFile sky;
    sky.record.start = *malloy::scene::begin_with("inner_planets");
    Playback years = std::move(*Playback::begin(*viewer::start_of(sky), std::nullopt, 0.0).run);
    MALLOY_CHECK_EQ(years.speed(), 864000.0);
    MALLOY_CHECK_EQ(years.speed_text(), std::string{"10 days"});
    years.play(0.0);
    for (int i = 1; i <= 10; ++i) // forty steps of six hours
    {
        years.advance(0.1 * i + 0.0001, std::nullopt);
    }
    MALLOY_CHECK_EQ(years.tick(), std::uint64_t{40});
    MALLOY_CHECK_EQ(years.clock_text(), std::string{"10 d 0 h"});
    years.set_speed_exponent(-3, 6.0);
    MALLOY_CHECK_EQ(years.speed_text(), std::string{"1.25 days"});
    years.advance(6.2001, std::nullopt); // and two
    years.advance(6.4001, std::nullopt);
    MALLOY_CHECK_EQ(years.tick(), std::uint64_t{42});

    // Steps half as long have another usual speed, and the run is shown about as fast.
    malloy::scenario::Scenario finer = years.scenario();
    finer.simulation.dt /= 2;
    Playback halved = std::move(*years.again(finer, std::nullopt, 7.0).run);
    halved.set_speed(864000.0, 7.0);
    MALLOY_CHECK_EQ(halved.speed_text(), std::string{"8 days"});
    halved.set_speed(1e300, 7.0);
    MALLOY_CHECK_EQ(halved.speed_exponent(), 6);
    // So is a kept copy whose steps are longer.
    const auto take_away = [&years](std::size_t which) {
        const malloy::scene::Id id =
            years.worlds().ids(malloy::scenario::EntityKind::Body).at(which);
        return years.change({malloy::scene::Remove{id}}, "");
    };
    MALLOY_CHECK_TRUE(take_away(4).empty());
    years.go_to(0, 7.0);
    MALLOY_CHECK_TRUE(take_away(3).empty());
    MALLOY_CHECK_EQ(years.copies().size(), std::size_t{1});
    finer.simulation.dt = 600.0;
    Playback short_steps = std::move(*years.again(finer, std::nullopt, 8.0).run);
    short_steps.set_speed(864000.0, 8.0);
    short_steps.open_copy(0, 8.0);
    MALLOY_CHECK_EQ(short_steps.dt(), 21600.0);
    MALLOY_CHECK_EQ(short_steps.speed_text(), std::string{"10 days"});

    Playback fast = begun(s);
    fast.set_speed_exponent(3, 0.0);
    fast.play(0.0);
    fast.advance(0.0502, std::nullopt);
    MALLOY_CHECK_EQ(fast.tick(), std::uint64_t{401});
    return 0;
}

// Trails belong to the two sciences whose bodies are points, sampled on the plot
// interval, never per frame, and end where the run is.
int test_trails()
{
    Playback r = begun(load("inclined_orbits.scn")); // 12000 steps: every 6 ticks
    r.play(0.0);
    r.advance(0.0205, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{20});
    MALLOY_CHECK_EQ(r.history().interval(), std::uint64_t{6});
    MALLOY_CHECK_TRUE(r.leaves_trails());
    const std::vector<malloy::scene::Id>& bodies = r.worlds().ids(run::EntityKind::Body);
    MALLOY_CHECK_EQ(r.trails().paths().size(), std::size_t{3});
    using Ticks = std::vector<std::uint64_t>;
    MALLOY_CHECK_TRUE(r.trails().paths().at(bodies[1]).ticks == (Ticks{0, 6, 12, 18}));
    const malloy::math::Vec3 at_12 = r.trails().paths().at(bodies[1]).positions[2];
    r.pause(0.1);
    r.go_to(13, 0.1);
    r.advance(0.1, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{13});
    MALLOY_CHECK_TRUE(r.trails().paths().at(bodies[1]).ticks == (Ticks{0, 6, 12}));
    while (r.tick() < 20)
    {
        r.step(0.1);
    }
    MALLOY_CHECK_TRUE(r.trails().paths().at(bodies[1]).ticks == (Ticks{0, 6, 12, 18}));
    MALLOY_CHECK_TRUE(r.trails().paths().at(bodies[1]).positions[2].x == at_12.x);
    // By the bodies' places in a frame, which is how they are drawn.
    const viewer::TrailList list = r.trails().of({bodies[2], malloy::scene::no_id, bodies[0]});
    MALLOY_CHECK_TRUE(list.size() == 3 && list[1] == nullptr);
    MALLOY_CHECK_TRUE(list[0] == &r.trails().paths().at(bodies[2]));

    const Playback springs = begun(load("spring_tetrahedron.scn"));
    MALLOY_CHECK_FALSE(springs.leaves_trails());
    MALLOY_CHECK_TRUE(springs.trails().paths().empty());
    return 0;
}

// Changing a run while it goes (ADR 0022): the states after it are those of a world that
// was changed by hand at the same step, undo goes back to just before it, and what was
// recorded of another future is gone.
int test_changing()
{
    namespace scene = malloy::scene;
    using State = std::string;
    const run::Scenario s = load("box_stack.scn");
    // What a file says of such a box with that mass.
    const auto heavy = parsed("type rigid3d\nrigid_box3d 5 0.45 0.35 0.2 0 0 0 0 0 0 0 0 0 0 0 0 0\n")
                           .rigid_bodies3d.front();
    const auto plain = [&](int steps, std::optional<int> heavy_at) {
        auto world = run::make_rigid3d_world(s);
        for (int i = 0; i < steps; ++i)
        {
            if (heavy_at == i)
            {
                auto body = world.bodies()[1];
                body.mass = 5.0;
                body.inertia = heavy.inertia;
                world.replace(1, body);
            }
            world.step();
        }
        return state_of(world);
    };
    Playback r = begun(s);
    const scene::Id box = r.worlds().at({run::EntityKind::Body, 1});
    const auto mass = [&](double value) {
        return r.change({scene::Set{box, "mass", {value}}}, std::to_string(box) + " mass");
    };
    const auto run_to = [&r](std::uint64_t tick) {
        r.go_to(tick, 0.0);
        r.advance(0.0, std::nullopt);
    };
    run_to(100);
    const State before = state_of(r);
    const std::uint64_t version = r.version();
    MALLOY_CHECK_TRUE(mass(3.0).empty());
    MALLOY_CHECK_TRUE(mass(4.0).empty()); // the same hand: one change, undone together
    MALLOY_CHECK_TRUE(mass(5.0).empty());
    r.end_field();
    MALLOY_CHECK_EQ(r.edits(), std::size_t{1});
    MALLOY_CHECK_TRUE(r.version() > version);
    MALLOY_CHECK_TRUE(r.changes_text() == "Step 100: Box 2: Mass 5 M\n");
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    run_to(150);
    MALLOY_CHECK_TRUE(state_of(r) == plain(150, 100));

    // Refused: why, and nothing has changed.
    const std::vector<scene::Problem> problems = mass(-1.0);
    MALLOY_CHECK_TRUE(problems.size() == 1 && problems[0].field == "mass");
    MALLOY_CHECK_TRUE(state_of(r) == plain(150, 100));
    MALLOY_CHECK_EQ(r.edits(), std::size_t{1});

    // Undo goes to just before the change, and the run is the one without it.
    r.undo(0.0);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{100});
    MALLOY_CHECK_TRUE(state_of(r) == before);
    MALLOY_CHECK_TRUE(r.history().ticks().back() == 100);
    MALLOY_CHECK_EQ(r.edits(), std::size_t{0});
    r.undo(0.0); // nothing left
    MALLOY_CHECK_TRUE(state_of(r) == before);
    run_to(150);
    MALLOY_CHECK_TRUE(state_of(r) == plain(150, std::nullopt));
    r.redo(0.0); // and back to just after it
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{100});
    run_to(150);
    MALLOY_CHECK_TRUE(state_of(r) == plain(150, 100));

    // A run that is playing plays on, from where undo takes it.
    r.play(0.0);
    r.undo(0.0);
    MALLOY_CHECK_EQ(r.state(), RunState::Running);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{100});
    r.pause(0.0);
    r.redo(0.0);

    // A change made after going back takes the place of the later one, and the run with
    // that is kept.
    run_to(200);
    const State with_five = plain(200, 100);
    MALLOY_CHECK_TRUE(state_of(r) == with_five);
    run_to(50);
    MALLOY_CHECK_TRUE(r.copies().empty());
    MALLOY_CHECK_TRUE(mass(7.0).empty());
    MALLOY_CHECK_TRUE(r.copies().size() == 1 && r.kept() == 1);
    MALLOY_CHECK_TRUE(r.copies()[0].edits == 1 && r.copies()[0].changed == 100 &&
                      r.copies()[0].last == "Box 2: Mass 5 M");
    MALLOY_CHECK_TRUE(r.history().ticks().back() == 50);
    r.open_copy(0, 0.0);
    r.advance(0.0, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{50});
    run_to(200);
    MALLOY_CHECK_TRUE(state_of(r) == with_five);
    MALLOY_CHECK_TRUE(r.copies().size() == 1 && r.copies()[0].last == "Box 2: Mass 7 M");
    for (int i = 0; i < 9; ++i) // and no more than a few of them
    {
        run_to(i % 2 == 0 ? 20 : 30);
        r.end_field();
        MALLOY_CHECK_TRUE(mass(1.0 + i).empty());
        run_to(60);
        r.end_field();
        MALLOY_CHECK_TRUE(mass(20.0 + i).empty());
    }
    MALLOY_CHECK_EQ(r.copies().size(), Playback::most_copies);

    // A change stops a run that is on its way somewhere, where it is.
    r.go_to(4000, 0.0);
    r.advance(0.0, 0.0);
    const std::uint64_t here = r.tick();
    MALLOY_CHECK_TRUE(r.state() == RunState::Going && here < 4000);
    MALLOY_CHECK_FALSE(mass(-2.0).empty()); // refused, and it goes on
    MALLOY_CHECK_TRUE(r.state() == RunState::Going && r.going_to() == std::uint64_t{4000});
    MALLOY_CHECK_TRUE(mass(2.0).empty());
    MALLOY_CHECK_EQ(r.tick(), here);
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    // So does Pause on the way that undo leads, and then nothing leads there any more.
    r.go_to(0, 0.0);
    r.redo(0.0);
    r.pause(0.0);
    MALLOY_CHECK_TRUE(mass(2.5).empty());
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{0});

    // The same run with other settings of its start: what was changed is changed again at
    // the same time, and a name stays.
    Playback named = begun(s);
    MALLOY_CHECK_TRUE(named.change({scene::SetName{box, "Crate"}}, {}).empty());
    named.go_to(100, 0.0);
    named.advance(0.0, std::nullopt);
    MALLOY_CHECK_TRUE(named.change({scene::Set{box, "mass", {5.0}}}, {}).empty());
    run::Scenario half = s;
    half.simulation.dt = s.simulation.dt / 2;
    Playback::Begun again = named.again(half, std::nullopt, 0.0);
    MALLOY_CHECK_TRUE(again.run.has_value() && again.run->tick() == 0);
    MALLOY_CHECK_TRUE(again.run->version() > named.version());
    MALLOY_CHECK_TRUE(again.run->changes_text() ==
                      "Step 0: Name Box 2 Crate\nStep 200: Crate: Mass 5 M\n");
    MALLOY_CHECK_TRUE(again.run->scene().label(box) == "Crate");

    // An old copy comes back with the settings it was started with, its length included.
    Playback& halved = *again.run;
    const auto halved_to = [&halved](std::uint64_t tick) {
        halved.go_to(tick, 0.0);
        halved.advance(0.0, std::nullopt);
    };
    halved_to(300);
    halved_to(50);
    MALLOY_CHECK_TRUE(halved.change({scene::Set{box, "mass", {2.0}}}, {}).empty());
    MALLOY_CHECK_EQ(halved.copies().size(), std::size_t{1});
    run::Scenario shorter = s;
    shorter.steps = 40;
    Playback::Begun third = halved.again(shorter, std::nullopt, 0.0);
    MALLOY_CHECK_TRUE(third.run.has_value() && third.run->stop() == std::uint64_t{40});
    third.run->open_copy(0, 0.0);
    third.run->advance(0.0, std::nullopt);
    MALLOY_CHECK_EQ(third.run->tick(), std::uint64_t{50});
    MALLOY_CHECK_EQ(third.run->dt(), s.simulation.dt / 2);
    MALLOY_CHECK_EQ(third.run->scenario().steps, s.steps);
    MALLOY_CHECK_TRUE(third.run->stop() == static_cast<std::uint64_t>(s.steps));
    MALLOY_CHECK_TRUE(third.run->changes_text() ==
                      "Step 0: Name Box 2 Crate\nStep 200: Crate: Mass 5 M\n");

    // The graph has nothing of a change that was taken back, or not yet put back, whichever
    // side of it that was done from.
    const auto same_graph = [](const Playback& a, const Playback& b) {
        const auto& x = a.history();
        const auto& y = b.history();
        std::size_t shared = 0;
        for (std::size_t i = 0; i < x.size(); ++i)
        {
            const auto at = std::find(y.ticks().begin(), y.ticks().end(), x.ticks()[i]);
            if (at == y.ticks().end())
            {
                continue;
            }
            ++shared;
            const auto j = static_cast<std::size_t>(at - y.ticks().begin());
            for (std::size_t c = 0; c < x.channels().size(); ++c)
            {
                const double one = x.channels()[c].values[i];
                const double other = y.channels()[c].values[j];
                if (one != other && !(std::isnan(one) && std::isnan(other)))
                {
                    return false;
                }
            }
        }
        return shared > 20;
    };
    const auto moved = [](Playback& p, std::uint64_t tick) {
        p.go_to(tick, 0.0);
        p.advance(0.0, std::nullopt);
    };
    Playback never = begun(s);
    moved(never, 300);
    Playback once = begun(s);
    moved(once, 99);
    MALLOY_CHECK_TRUE(once.change({scene::Set{box, "mass", {5.0}}}, {}).empty());
    moved(once, 300);
    MALLOY_CHECK_FALSE(same_graph(once, never));
    Playback both = begun(s);
    moved(both, 99);
    MALLOY_CHECK_TRUE(both.change({scene::Set{box, "mass", {5.0}}}, {}).empty());
    moved(both, 200);
    moved(both, 50);
    both.undo(0.0);
    moved(both, 300);
    MALLOY_CHECK_TRUE(same_graph(both, never));
    moved(both, 50);
    both.redo(0.0);
    moved(both, 300);
    MALLOY_CHECK_TRUE(same_graph(both, once));
    both.undo(0.0);
    moved(both, 300);
    MALLOY_CHECK_TRUE(same_graph(both, never));

    // Passing the step of a change is told, in both directions: a thing can be gone there.
    Playback fewer = begun(s);
    moved(fewer, 30);
    MALLOY_CHECK_TRUE(fewer.change(fewer.worlds().removal(box), {}).empty());
    std::uint64_t told = fewer.version();
    moved(fewer, 10);
    MALLOY_CHECK_TRUE(fewer.version() != told && fewer.worlds().has(box));
    told = fewer.version();
    moved(fewer, 29);
    MALLOY_CHECK_EQ(fewer.version(), told);
    moved(fewer, 31);
    MALLOY_CHECK_TRUE(fewer.version() != told && !fewer.worlds().has(box));

    // Dragged while it stands, a body leaves one place on its trail, the last.
    Playback orbits = begun(load("inclined_orbits.scn"));
    const scene::Id planet = orbits.worlds().at({run::EntityKind::Body, 1});
    moved(orbits, 60);
    for (int i = 1; i <= 5; ++i)
    {
        MALLOY_CHECK_TRUE(orbits.change({scene::Set{planet, "px", {1.0, 0.1 * i, 0.0}}}, "px")
                              .empty());
    }
    const auto& path = orbits.trails().paths().at(planet);
    MALLOY_CHECK_TRUE(std::adjacent_find(path.ticks.begin(), path.ticks.end(),
                                         std::greater_equal<>{}) == path.ticks.end());
    MALLOY_CHECK_TRUE(path.ticks.back() == 60 && path.positions.back().y == 0.5);

    // A failed step is another step once something has changed.
    Playback gone = begun(parsed("type nbody3d\ndt 1.0\nsteps 50\ng 0\n"
                                 "body3 1.0 1.0e154 0.0 0.0 1.0e153 0.0 0.0\n"));
    gone.go_to(50, 0.0);
    gone.advance(0.0, std::nullopt);
    MALLOY_CHECK_EQ(gone.state(), RunState::Failed);
    const scene::Id body = gone.worlds().at({run::EntityKind::Body, 0});
    MALLOY_CHECK_TRUE(gone.change({scene::Set{body, "vx", {0.0, 0.0, 0.0}}}, {}).empty());
    MALLOY_CHECK_EQ(gone.state(), RunState::Paused);
    MALLOY_CHECK_TRUE(gone.step(0.0));
    return 0;
}

// The viewer without a window prints the lines of a plain loop, stops where it is told
// to, and says which step failed.
int test_headless()
{
    const run::Scenario s = load("spring_tetrahedron.scn");
    auto plain = run::make_spring3d_world(s);
    std::string lines = run::report_line(0, run::readout(plain)) + '\n';
    std::string short_lines = lines;
    for (int tick = 1; tick <= s.steps; ++tick)
    {
        MALLOY_CHECK_TRUE(plain.step().ok());
        if (tick % s.output_every == 0)
        {
            lines += run::report_line(tick, run::readout(plain)) + '\n';
            short_lines = tick <= 2 * s.output_every ? lines : short_lines;
        }
    }
    viewer::Options options;
    options.path = "net.scn";
    std::ostringstream out;
    std::ostringstream errors;
    MALLOY_CHECK_EQ(viewer::run_headless(options, s, run::make_spring3d_world, out, errors), 0);
    MALLOY_CHECK_EQ(out.str(), lines);
    options.stop_at = static_cast<std::uint64_t>(2 * s.output_every + 1);
    out.str("");
    MALLOY_CHECK_EQ(viewer::run_headless(options, s, run::make_spring3d_world, out, errors), 0);
    MALLOY_CHECK_EQ(out.str(), short_lines);
    MALLOY_CHECK_TRUE(errors.str().empty());

    const run::Scenario gone = parsed("type nbody3d\ndt 1.0\nsteps 50\noutput_every 1\ng 0\n"
                                      "body3 1.0 1.0e154 0.0 0.0 1.0e153 0.0 0.0\n");
    options = viewer::Options{};
    options.path = "gone.scn";
    MALLOY_CHECK_EQ(viewer::run_headless(options, gone, run::make_nbody3d_world, out, errors), 1);
    MALLOY_CHECK_EQ(errors.str(), std::string{"gone.scn: step 4 failed\n"});
    return 0;
}

// A hand on a thing: shown in a copy, made one change on letting go, and none after Esc.
int test_hands()
{
    namespace view3d = malloy::view3d;
    namespace scene = malloy::scene;
    using malloy::math::Vec2;
    using malloy::math::Vec3;
    using view3d::Handle;
    using viewer::Grip;
    using viewer::Hands;
    using viewer::Tool;

    Playback r = begun(load("box_stack.scn"));
    view3d::PickView view;
    view.camera.position = Vec3{4.0, -6.0, 3.5};
    view.camera.target = Vec3{0.0, 0.0, 0.5};
    view.aspect = 1.6;
    view.viewport_height_pixels = 700.0;
    const scene::Id box = r.worlds().at({run::EntityKind::Body, 0});
    const Vec3 began = scene::motion_of(r.worlds(), box)->position;
    const auto seen = [&view](const Vec3& p) {
        const Vec3 at = view3d::project(view.camera, view.aspect, p);
        return Vec2{at.x, at.y};
    };
    const auto place = [&](const Hands& hands) {
        return scene::motion_of(hands.shown(r), box)->position;
    };
    const std::string before = state_of(r);

    // Up by about 0.5: on a round number, the other two as they were to the last bit.
    Hands hands;
    MALLOY_CHECK_TRUE(hands.take({Grip::Act::Take, Handle::Z, seen(began), false}, Tool::Move, r,
                                 box, view).empty());
    MALLOY_CHECK_TRUE(hands.holding());
    const Vec3 up = began + Vec3{0.0, 0.0, 0.5};
    MALLOY_CHECK_TRUE(
        hands.take({Grip::Act::Hold, Handle::None, seen(up), false}, Tool::Move, r, box, view)
            .empty());
    MALLOY_CHECK_NEAR(place(hands).z, up.z, 0.002);
    MALLOY_CHECK_TRUE(place(hands).x == began.x && place(hands).y == began.y);
    MALLOY_CHECK_TRUE(state_of(r) == before);
    viewer::ToolMarks marks = hands.marks(Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(marks.held == Handle::Z && !marks.refused);
    MALLOY_CHECK_EQ(marks.words, "z = " + run::format_number(place(hands).z) + " L");
    MALLOY_CHECK_TRUE(marks.words.size() <= std::string{"z = 1.555 L"}.size());
    const double z = place(hands).z;
    const auto change = hands.take({Grip::Act::LetGo, Handle::None, seen(up), false}, Tool::Move,
                                   r, box, view);
    MALLOY_CHECK_TRUE(change.size() == 1 && !hands.holding());
    MALLOY_CHECK_TRUE(r.change(change, {}).empty());
    MALLOY_CHECK_EQ(r.edits(), std::size_t{1});
    MALLOY_CHECK_TRUE(scene::motion_of(r.worlds(), box)->position.z == z);
    r.undo(0.0);
    MALLOY_CHECK_TRUE(state_of(r) == before);

    // In steps the number is one of them; and back where it began there is nothing to make.
    hands.take({Grip::Act::Take, Handle::X, seen(began), true}, Tool::Move, r, box, view);
    hands.take({Grip::Act::Hold, Handle::None, seen(began + Vec3{0.83, 0.0, 0.0}), true},
               Tool::Move, r, box, view);
    const double step = view3d::handy_step(view, began);
    MALLOY_CHECK_NEAR(std::remainder(place(hands).x, step), 0.0, 1e-12);
    MALLOY_CHECK_NEAR(place(hands).x, began.x + 0.83, step);
    hands.take({Grip::Act::Hold, Handle::None, seen(began), true}, Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(place(hands).x == began.x);
    MALLOY_CHECK_TRUE(hands.take({Grip::Act::LetGo, Handle::None, seen(began), true}, Tool::Move,
                                 r, box, view).empty());

    // Esc.
    hands.take({Grip::Act::Take, Handle::Free, seen(began), false}, Tool::Move, r, box, view);
    hands.take({Grip::Act::Hold, Handle::None, seen(up), false}, Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(place(hands).z != began.z);
    MALLOY_CHECK_TRUE(
        hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Move, r, box, view)
            .empty());
    MALLOY_CHECK_TRUE(!hands.holding() && place(hands).z == began.z);

    // Turned twice, about two axes: each is made after what was there.
    const auto turn = [&](Handle part, double angle) {
        const Vec3 axis = view3d::handle_axis(part);
        const Vec3 arm = Vec3{axis.y, axis.z, axis.x} * 0.5;
        const auto at = [&](double a) {
            return seen(began + malloy::math::rotate(malloy::math::from_axis_angle(axis, a), arm));
        };
        hands.take({Grip::Act::Take, part, at(0.0), true}, Tool::Turn, r, box, view);
        for (int i = 1; i <= 20; ++i) // more than half a turn is told from the pieces
        {
            hands.take({Grip::Act::Hold, Handle::None, at(angle * i / 20.0), true}, Tool::Turn, r,
                       box, view);
        }
        const auto made = hands.take({Grip::Act::LetGo, Handle::None, at(angle), true}, Tool::Turn,
                                     r, box, view);
        return !made.empty() && r.change(made, {}).empty();
    };
    constexpr double quarter = 1.5707963267948966;
    MALLOY_CHECK_TRUE(turn(Handle::Z, 3.0 * quarter));
    MALLOY_CHECK_TRUE(turn(Handle::X, quarter));
    MALLOY_CHECK_EQ(r.edits(), std::size_t{2});
    const malloy::math::Quat now = r.worlds().rigid()->bodies()[0].orientation;
    // Its own x axis went to -y and then to -z, and its z axis to -y.
    const Vec3 x = malloy::math::rotate(now, Vec3{1.0, 0.0, 0.0});
    const Vec3 up_axis = malloy::math::rotate(now, Vec3{0.0, 0.0, 1.0});
    MALLOY_CHECK_NEAR(x.z, -1.0, 1e-9);
    MALLOY_CHECK_NEAR(up_axis.y, -1.0, 1e-9);
    r.undo(0.0);
    r.undo(0.0);

    // A throw from rest: the arrow ends where the hand is, and the run goes as was shown.
    hands.take({Grip::Act::Take, Handle::Free, seen(began), false}, Tool::Throw, r, box, view);
    const Vec3 tip = began + Vec3{0.0, 0.0, 1.0};
    hands.take({Grip::Act::Hold, Handle::None, seen(tip), false}, Tool::Throw, r, box, view);
    const scene::Motion thrown = *scene::motion_of(hands.shown(r), box);
    const Vec2 end = seen(began + thrown.velocity);
    MALLOY_CHECK_NEAR(end.x, seen(tip).x, 1e-3);
    MALLOY_CHECK_NEAR(end.y, seen(tip).y, 1e-3);
    hands.look_ahead(Tool::Throw, r, box, std::nullopt);
    marks = hands.marks(Tool::Throw, r, box, view);
    MALLOY_CHECK_EQ(marks.words,
                    run::format_number(malloy::math::length(thrown.velocity)) + " L / T");
    MALLOY_CHECK_TRUE(!marks.path.empty());
    const auto push = hands.take({Grip::Act::LetGo, Handle::None, seen(tip), false}, Tool::Throw,
                                 r, box, view);
    MALLOY_CHECK_TRUE(push.size() == 1 && std::holds_alternative<scene::Push>(push[0]));
    MALLOY_CHECK_TRUE(r.change(push, {}).empty());

    // Larger: the side that the eye sees is pulled, and the one behind it stays.
    while (r.edits() > 0)
    {
        r.undo(0.0);
    }
    const auto size = [&] { return scene::size_of(hands.shown(r), box).value(); };
    const scene::Size small = size();
    MALLOY_CHECK_EQ(hands.marks(Tool::Size, r, box, view).handles.size(), std::size_t{4});
    const Vec3 front = began - Vec3{0.0, small.across[1] * 0.5, 0.0}; // the eye is at y = -6
    const Vec3 pulled = front - Vec3{0.0, 0.5, 0.0};
    hands.take({Grip::Act::Take, Handle::Y, seen(front), false}, Tool::Size, r, box, view);
    hands.take({Grip::Act::Hold, Handle::None, seen(pulled), false}, Tool::Size, r, box, view);
    MALLOY_CHECK_NEAR(size().across[1], small.across[1] + 0.5, 0.003);
    MALLOY_CHECK_NEAR(size().center.y + size().across[1] * 0.5,
                      began.y + small.across[1] * 0.5, 1e-12);
    MALLOY_CHECK_TRUE(size().across[0] == small.across[0] && size().center.x == began.x);
    marks = hands.marks(Tool::Size, r, box, view);
    MALLOY_CHECK_EQ(marks.words, run::format_number(size().across[1]) + " L across");
    // In steps, and no thinner than one of them however far it is pushed in.
    hands.take({Grip::Act::Hold, Handle::None, seen(pulled), true}, Tool::Size, r, box, view);
    MALLOY_CHECK_NEAR(std::remainder(size().across[1], step), 0.0, 1e-12);
    hands.take({Grip::Act::Hold, Handle::None, seen(began + Vec3{0.0, 2.0, 0.0}), true},
               Tool::Size, r, box, view);
    MALLOY_CHECK_NEAR(size().across[1], step, 1e-12);
    hands.take({Grip::Act::Hold, Handle::None, seen(front), false}, Tool::Size, r, box, view);
    MALLOY_CHECK_TRUE(hands.take({Grip::Act::LetGo, Handle::None, seen(front), false}, Tool::Size,
                                 r, box, view).empty()); // as it was
    // The ring is outside of the box, and stays under the hand that takes the corner twice as
    // far from the foot: then all of it is twice as large, in one step to undo.
    const auto ring_at = [&] {
        const std::vector<Vec2> points =
            hands.marks(Tool::Size, r, box, view).handles.back().points;
        Vec2 middle{};
        for (const Vec2& p : points)
        {
            middle = middle + p * (1.0 / static_cast<double>(points.size()));
        }
        return middle;
    };
    const auto pixels = [&](const Vec2& a, const Vec2& b) {
        return std::hypot((a.x - b.x) * view.aspect, a.y - b.y) * 350.0;
    };
    const Vec2 ring = ring_at();
    const Vec3 foot = scene::foot(small);
    const Vec3 half{small.across[0] * 0.5, small.across[1] * 0.5, small.across[2] * 0.5};
    std::optional<Vec3> corner; // that it is at
    for (int i = 0; i < 8; ++i)
    {
        const Vec3 at = began + Vec3{(i & 1) != 0 ? half.x : -half.x,
                                     (i & 2) != 0 ? half.y : -half.y,
                                     (i & 4) != 0 ? half.z : -half.z};
        MALLOY_CHECK_TRUE(pixels(seen(at), seen(foot)) < pixels(ring, seen(foot)));
        corner = std::abs(pixels(seen(at), ring) - 20.0) < 1e-6 ? std::optional{at} : corner;
    }
    MALLOY_CHECK_TRUE(corner.has_value());
    const Vec2 out = seen(foot + (*corner - foot) * 2.0);
    hands.take({Grip::Act::Take, Handle::Free, seen(*corner), false}, Tool::Size, r, box, view);
    // Through the foot and beyond: as small as a step, and not larger again.
    hands.take({Grip::Act::Hold, Handle::None, seen(foot - (*corner - foot)), true}, Tool::Size, r,
               box, view);
    MALLOY_CHECK_NEAR(size().across[0], step, 1e-12);
    hands.take({Grip::Act::Hold, Handle::None, out, false}, Tool::Size, r, box, view);
    MALLOY_CHECK_NEAR(pixels(ring_at(), out), 20.0, 1.5);
    MALLOY_CHECK_TRUE(hands.marks(Tool::Size, r, box, view).words.ends_with(" L"));
    const auto larger =
        hands.take({Grip::Act::LetGo, Handle::None, out, false}, Tool::Size, r, box, view);
    MALLOY_CHECK_EQ(larger.size(), std::size_t{2});
    MALLOY_CHECK_TRUE(r.change(larger, {}).empty());
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_NEAR(size().across[i], small.across[i] * 2.0, 0.005);
    }
    MALLOY_CHECK_NEAR(size().center.z - size().across[2] * 0.5, began.z - small.across[2] * 0.5,
                      1e-12);
    r.undo(0.0);
    MALLOY_CHECK_TRUE(state_of(r) == before);

    // A number that is handed in under a hand is not taken back by it.
    hands.take({Grip::Act::Take, Handle::Z, seen(began), false}, Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(r.change({scene::Set{box, "px", {1.5, began.y, began.z}}}, "px").empty());
    hands.take({Grip::Act::Hold, Handle::None, seen(up), false}, Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(hands.holding() && place(hands).x == 1.5);
    hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Move, r, box, view);

    // Letting go in the moment that the run was changed by something else makes nothing, and
    // lets go.
    hands.take({Grip::Act::Take, Handle::Z, seen(began), false}, Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(r.change({scene::Set{box, "px", {began.x, began.y, began.z}}}, "").empty());
    MALLOY_CHECK_TRUE(
        hands.take({Grip::Act::LetGo, Handle::None, seen(up), false}, Tool::Move, r, box, view)
            .empty());
    MALLOY_CHECK_FALSE(hands.holding());
    // And so a step: what is held is of the step that it is at now.
    hands.take({Grip::Act::Take, Handle::Free, seen(began), false}, Tool::Throw, r, box, view);
    MALLOY_CHECK_TRUE(r.step(0.0));
    hands.take({Grip::Act::Hold, Handle::None, seen(up), false}, Tool::Throw, r, box, view);
    const double fell = malloy::math::length(scene::motion_of(r.worlds(), box)->velocity);
    MALLOY_CHECK_TRUE(hands.marks(Tool::Throw, r, box, view).words ==
                      run::format_number(fell) + " L / T");
    hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Throw, r, box, view);
    r.go_to(0, 0.0);
    r.advance(0.0, std::nullopt);

    // The ring in steps, from above: to the right, and neither up nor down.
    view3d::PickView above = view;
    above.camera.position = began + Vec3{0.0, 0.0, 9.0};
    above.camera.target = began;
    above.camera.up = Vec3{0.0, 1.0, 0.0};
    const Vec2 right{0.3, 0.0};
    hands.take({Grip::Act::Take, Handle::Free, {}, true}, Tool::Move, r, box, above);
    hands.take({Grip::Act::Hold, Handle::None, right, true}, Tool::Move, r, box, above);
    MALLOY_CHECK_TRUE(place(hands).x > began.x + 1.0);
    MALLOY_CHECK_TRUE(place(hands).y == began.y && place(hands).z == began.z);
    hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Move, r, box, above);

    // Nowhere that cannot be seen: it stays at the last place that can.
    hands.take({Grip::Act::Take, Handle::Free, seen(began), false}, Tool::Move, r, box, view);
    hands.take({Grip::Act::Hold, Handle::None, seen(up), false}, Tool::Move, r, box, view);
    const double seen_last = place(hands).z;
    view3d::PickView near_far = view;
    near_far.camera.far_plane = 30.0;
    hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Move, r, box, view);
    MALLOY_CHECK_TRUE(seen_last > began.z);
    hands.take({Grip::Act::Take, Handle::Y, seen(began), false}, Tool::Move, r, box, near_far);
    for (double y = 1.0; y < 500.0; y *= 1.5)
    {
        hands.take({Grip::Act::Hold, Handle::None, seen(began + Vec3{0.0, y, 0.0}), false},
                   Tool::Move, r, box, near_far);
    }
    MALLOY_CHECK_TRUE(place(hands).y > 5.0 && place(hands).y < 30.0);
    hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Move, r, box, near_far);

    // Nothing to take hold of: no tool, no handle, a plane, and a point that cannot be turned.
    hands.take({Grip::Act::Take, Handle::Z, {}, false}, Tool::Select, r, box, view);
    MALLOY_CHECK_FALSE(hands.holding());
    hands.take({Grip::Act::Take, Handle::None, {}, false}, Tool::Move, r, box, view);
    MALLOY_CHECK_FALSE(hands.holding());
    const scene::Id floor = r.worlds().at({run::EntityKind::Plane, 0});
    hands.take({Grip::Act::Take, Handle::Z, {}, false}, Tool::Move, r, floor, view);
    MALLOY_CHECK_FALSE(hands.holding());
    MALLOY_CHECK_TRUE(hands.marks(Tool::Move, r, floor, view).handles.empty());
    Playback orbits = begun(load("inclined_orbits.scn"));
    const scene::Id planet = orbits.worlds().at({run::EntityKind::Body, 1});
    hands.take({Grip::Act::Take, Handle::Z, {}, false}, Tool::Turn, orbits, planet, view);
    MALLOY_CHECK_FALSE(hands.holding());
    MALLOY_CHECK_TRUE(hands.marks(Tool::Turn, orbits, planet, view).handles.empty());
    hands.take({Grip::Act::Take, Handle::Z, {}, false}, Tool::Size, orbits, planet, view);
    MALLOY_CHECK_FALSE(hands.holding());
    MALLOY_CHECK_TRUE(hands.marks(Tool::Size, orbits, planet, view).handles.empty());

    // Of a thing that moves, only what the hand changes: seen along y, a little to the side.
    for (int i = 0; i < 300; ++i)
    {
        orbits.step(0.0);
    }
    const scene::Motion moving = *scene::motion_of(orbits.worlds(), planet);
    view3d::PickView along_y = view;
    along_y.camera.position = moving.position + Vec3{0.0, -6.0, 0.0};
    along_y.camera.target = moving.position;
    for (const bool steps : {false, true})
    {
        hands.take({Grip::Act::Take, Handle::Free, {}, steps}, Tool::Throw, orbits, planet, along_y);
        hands.take({Grip::Act::Hold, Handle::None, {0.2, 0.0}, steps}, Tool::Throw, orbits, planet,
                   along_y);
        const Vec3 to = scene::motion_of(hands.shown(orbits), planet)->velocity;
        MALLOY_CHECK_TRUE(to.x > moving.velocity.x + 0.3);
        MALLOY_CHECK_TRUE(to.y == moving.velocity.y && to.z == moving.velocity.z);
        hands.take({Grip::Act::Cancel, Handle::None, {}, false}, Tool::Throw, orbits, planet,
                   along_y);
    }
    orbits.go_to(0, 0.0);
    orbits.advance(0.0, std::nullopt);

    // After going back the later changes are still to come, and the path ends where they do.
    Playback changed = begun(load("inclined_orbits.scn"));
    const Vec3 kick{0.0, 0.0, 2e-3};
    for (int i = 0; i < 200; ++i)
    {
        changed.step(0.0);
    }
    MALLOY_CHECK_TRUE(changed.change({scene::Push{planet, kick, {}}}, {}).empty());
    changed.go_to(0, 0.0);
    changed.advance(0.0, std::nullopt);
    MALLOY_CHECK_TRUE(changed.tick() == 0);
    hands.look_ahead(Tool::Throw, changed, planet, std::nullopt);
    std::size_t places = 0;
    for (const auto& line : hands.marks(Tool::Throw, changed, planet, view).path)
    {
        places += line.size();
    }
    MALLOY_CHECK_EQ(places, std::size_t{201});

    // Time that stands still is not made up for.
    double clock = 0.0;
    orbits.play(clock);
    play_until(orbits, clock, [&] { return orbits.tick() > 100; });
    const std::uint64_t held_at = orbits.tick();
    for (int i = 0; i < 300; ++i)
    {
        clock += 1.0 / 60.0;
        orbits.hold(clock);
    }
    MALLOY_CHECK_TRUE(orbits.tick() == held_at && orbits.state() == viewer::RunState::Running);
    clock += 1.0 / 60.0;
    orbits.advance(clock, std::nullopt);
    MALLOY_CHECK_TRUE(orbits.tick() > held_at && orbits.tick() <= held_at + 17);
    return 0;
}

// What theory says begins again at each change, and is the same whichever way the run comes
// to a step.
int test_answers()
{
    namespace scene = malloy::scene;
    Playback r = begun(load("box_collision.scn"));
    const scene::Id box = r.worlds().at({run::EntityKind::Body, 0});
    const auto run_to = [&r](std::uint64_t tick) {
        r.go_to(tick, 0.0);
        r.advance(0.0, std::nullopt);
    };
    const auto momentum = [&r] {
        const std::vector<scene::Answer> all = r.answers();
        return all.size() == 3 && all[1].label == "Momentum" ? all[1].known : -1.0;
    };
    const auto push = [&](double by) {
        r.end_field();
        return r.change({scene::Push{box, {0, by, 0}, std::nullopt}}, {}).empty();
    };
    const double first = momentum();
    MALLOY_CHECK_TRUE(first > 0.0 && r.left_alone_since() == 0);
    run_to(40);
    MALLOY_CHECK_TRUE(r.change({scene::SetName{box, "Crate"}}, {}).empty());
    MALLOY_CHECK_TRUE(r.left_alone_since() == 0 && momentum() == first); // a name does nothing
    run_to(50);
    MALLOY_CHECK_TRUE(push(2.0));
    MALLOY_CHECK_EQ(r.left_alone_since(), std::uint64_t{50});
    const double second = momentum();
    MALLOY_CHECK_NEAR(second, std::hypot(first, 2.0), 1e-12);
    run_to(80);
    MALLOY_CHECK_TRUE(push(1.0));
    MALLOY_CHECK_TRUE(push(1.0)); // twice at the same step
    const double third = momentum();
    MALLOY_CHECK_NEAR(third, std::hypot(first, 4.0), 1e-12);
    run_to(120);
    const auto seen = [&](std::uint64_t tick, std::uint64_t since, double known) {
        run_to(tick);
        return r.tick() == tick && r.left_alone_since() == since && momentum() == known;
    };
    MALLOY_CHECK_TRUE(seen(120, 80, third) && seen(60, 50, second) && seen(20, 0, first) &&
                      seen(80, 80, third) && seen(0, 0, first) && seen(50, 50, second) &&
                      seen(120, 80, third));
    r.undo(0.0); // one of the two
    run_to(120);
    MALLOY_CHECK_NEAR(momentum(), std::hypot(first, 3.0), 1e-12);
    r.undo(0.0);
    MALLOY_CHECK_TRUE(seen(120, 50, second));
    r.redo(0.0);
    r.redo(0.0);
    MALLOY_CHECK_TRUE(seen(120, 80, third));
    // Undone and redone from before all of them, the ones between are still known.
    run_to(20);
    r.undo(0.0);
    r.redo(0.0);
    MALLOY_CHECK_TRUE(seen(60, 50, second) && seen(120, 80, third));
    // Between going back and the steps that lead there, something is said all the same.
    r.go_to(60, 0.0);
    MALLOY_CHECK_TRUE(r.left_alone_since() <= 60 && r.answers().size() == 3);
    r.advance(0.0, std::nullopt);
    // Another change after going back.
    run_to(60);
    MALLOY_CHECK_TRUE(push(-2.0));
    MALLOY_CHECK_EQ(r.left_alone_since(), std::uint64_t{60});
    MALLOY_CHECK_NEAR(momentum(), first, 1e-12);

    // So many changes that the first ones are forgotten: what is known then holds from where
    // the run was taken up again, and is right.
    Playback many = begun(load("box_collision.scn"));
    for (int i = 0; i < 100; ++i)
    {
        MALLOY_CHECK_TRUE(many.step(0.0));
        many.end_field();
        MALLOY_CHECK_TRUE(many.change({scene::Push{box, {0, 0.1, 0}, std::nullopt}}, {}).empty());
    }
    for (const std::uint64_t tick : {30, 90, 3, 100})
    {
        many.go_to(tick, 0.0);
        many.advance(0.0, std::nullopt);
        MALLOY_CHECK_TRUE(many.left_alone_since() <= tick);
        const std::vector<scene::Answer> all = many.answers();
        MALLOY_CHECK_NEAR(all.at(1).known, std::hypot(first, 0.1 * static_cast<double>(tick)),
                          1e-9);
        MALLOY_CHECK_NEAR(all.at(1).measured, all.at(1).known, 1e-9);
    }

    // The same with steps between them: what is known never holds from a later step than the
    // one that is shown, and how fast the balls are is counted there as well.
    Playback sparse = begun(load("hard_sphere_gas.scn"));
    const scene::Id ball = sparse.worlds().at({run::EntityKind::Body, 0});
    for (int i = 0; i < 20; ++i)
    {
        for (int k = 0; k < 20; ++k)
        {
            MALLOY_CHECK_TRUE(sparse.step(0.0));
        }
        sparse.end_field();
        MALLOY_CHECK_TRUE(sparse.change({scene::Push{ball, {0, 0.1, 0}, std::nullopt}}, {}).empty());
    }
    for (const std::uint64_t tick : {78, 62, 75, 61, 390})
    {
        sparse.go_to(tick, 0.0);
        sparse.advance(0.0, std::nullopt);
        MALLOY_CHECK_TRUE(sparse.left_alone_since() <= tick &&
                          sparse.left_alone_since() >= tick / 20 * 20);
        MALLOY_CHECK_TRUE(sparse.speeds().has_value());
        const std::vector<scene::Answer> all = sparse.answers();
        MALLOY_CHECK_NEAR(all.back().measured, all.back().known, 1e-9);
    }

    // They are in the graph, and how fast the balls of a gas are is counted.
    const auto& channels = r.history().channels();
    MALLOY_CHECK_TRUE(std::any_of(channels.begin(), channels.end(), [](const auto& c) {
        return c.label == scene::known_channel("Linear momentum (world) magnitude");
    }));
    MALLOY_CHECK_FALSE(r.speeds().has_value());
    Playback gas = begun(load("hard_sphere_gas.scn"));
    gas.go_to(300, 0.0);
    gas.advance(0.0, std::nullopt);
    MALLOY_CHECK_TRUE(gas.speeds()->last == 300 && gas.speeds()->first <= 101);
    return 0;
}

// Presses and releases between two looks at what is down.
int test_taps()
{
    viewer::Taps taps;
    const auto missed = [&taps](std::initializer_list<bool> changes) {
        for (const bool down : changes)
        {
            taps.note({7, down, 0});
        }
        std::string text;
        for (const viewer::Taps::Event& event : taps.take())
        {
            text += event.down ? 'd' : 'u';
        }
        return text;
    };
    MALLOY_CHECK_EQ(missed({}), std::string{});
    MALLOY_CHECK_EQ(missed({true}), std::string{});
    MALLOY_CHECK_EQ(missed({false}), std::string{});
    MALLOY_CHECK_EQ(missed({true, false}), std::string{"du"});
    MALLOY_CHECK_EQ(missed({false, true}), std::string{"ud"});
    MALLOY_CHECK_EQ(missed({true, false, true}), std::string{"ud"});
    MALLOY_CHECK_EQ(missed({true, false, true, false}), std::string{"dudu"});
    taps.note({1, true, 2});
    taps.note({2, true, 0});
    taps.note({1, false, 2});
    const auto both = taps.take();
    MALLOY_CHECK_TRUE(both.size() == 2 && both[0].key == 1 && both[0].mods == 2);
    return 0;
}
} // namespace

// The interface's logic, in interface_tests.cpp.
int run_interface_tests();
// Scene files and the road, in scene_tests.cpp.
int run_scene_tests();
int run_node_tests();

int main()
{
    if (test_same_states() != 0 || test_going_back_restores_hidden_state() != 0 ||
        test_going() != 0 || test_failed_step() != 0 || test_playback_details() != 0 || test_limits() != 0 ||
        test_trails() != 0 || test_changing() != 0 || test_answers() != 0 || test_hands() != 0 || test_taps() != 0 ||
        test_headless() != 0 || run_interface_tests() != 0 || run_scene_tests() != 0 ||
        run_node_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_viewer_tests passed\n";
    return 0;
}
