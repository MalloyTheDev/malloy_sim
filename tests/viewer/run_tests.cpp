#include <test_check.hpp>

#include <cstdint>
#include <cstring>
#include <functional>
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

#include "picture.hpp"
#include "run.hpp"

// The viewer's run controls (issue #81), driven without a window: whatever is
// pressed, the state at a tick is the state a plain loop reaches.
namespace
{
namespace run = malloy::scenario;
using viewer::Run;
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
    else
    {
        bodies = bytes_of(world.particles());
    }
    return bodies + run::copy_text(run::quantities(run::readout(world)));
}

// Advances one synthetic frame at a time until `done`.
template <typename World>
void play_until(Run<World>& r, double& now, const std::function<bool()>& done)
{
    for (int frame = 0; frame < 100000 && !done(); ++frame)
    {
        now += 1.0 / 60.0;
        r.advance(now, std::nullopt);
    }
}

// A run that is paused, stepped, sped up, slowed down, reset and played again
// passes through the states of an uninterrupted loop, and prints its lines.
template <typename World>
int check_same_states(const std::string& file, World (*make)(const run::Scenario&))
{
    const run::Scenario scenario = load(file);
    const std::uint64_t end = static_cast<std::uint64_t>(scenario.steps);
    MALLOY_CHECK_TRUE(end > 600);

    // The reference: no viewer code at all.
    World plain = make(scenario);
    std::vector<std::string> states{state_of(plain)};
    std::string lines = run::report_line(0, run::readout(plain)) + '\n';
    for (std::uint64_t tick = 1; tick <= end; ++tick)
    {
        MALLOY_CHECK_TRUE(plain.step().ok());
        // Every state early on, then the last one: enough to compare, without
        // keeping thousands of copies of the larger templates.
        if (tick <= 600 || tick == end)
        {
            states.push_back(state_of(plain));
        }
        if (tick % static_cast<std::uint64_t>(scenario.output_every) == 0)
        {
            lines += run::report_line(static_cast<std::int64_t>(tick), run::readout(plain)) + '\n';
        }
    }

    std::ostringstream reports;
    double now = 3.5;
    Run<World> r{scenario, make, {std::nullopt, &reports, true}, now};
    MALLOY_CHECK_EQ(r.state(), RunState::Ready);
    MALLOY_CHECK_TRUE(reports.str().empty());

    // Three single steps, play at 2x, pause, a long wait, slower, a reset.
    for (std::uint64_t tick = 1; tick <= 3; ++tick)
    {
        MALLOY_CHECK_TRUE(r.step());
        MALLOY_CHECK_EQ(r.tick(), tick);
        MALLOY_CHECK_TRUE(state_of(r.world()) == states[tick]);
    }
    MALLOY_CHECK_EQ(r.state(), RunState::Paused);
    r.set_speed_exponent(1, now);
    r.play(now);
    MALLOY_CHECK_EQ(r.state(), RunState::Running);
    MALLOY_CHECK_FALSE(r.step()); // refused while it plays
    play_until(r, now, [&] { return r.tick() >= 150; });
    r.pause(now);
    const std::uint64_t held = r.tick();
    MALLOY_CHECK_TRUE(held >= 150 && held < 600);
    now += 1000.0;
    r.advance(now, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), held); // paused time is not made up
    MALLOY_CHECK_TRUE(state_of(r.world()) == states[held]);
    r.play(now);
    r.advance(now, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), held); // nor repaid on play
    r.set_speed_exponent(-2, now);
    play_until(r, now, [&] { return r.tick() >= held + 20; });
    MALLOY_CHECK_TRUE(r.tick() < 600);
    MALLOY_CHECK_TRUE(state_of(r.world()) == states[r.tick()]);

    reports.str("");
    r.reset(now);
    MALLOY_CHECK_EQ(r.state(), RunState::Ready);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{0});
    MALLOY_CHECK_EQ(r.speed_exponent(), -2);
    MALLOY_CHECK_TRUE(state_of(r.world()) == states[0]);
    MALLOY_CHECK_EQ(r.history().size(), std::size_t{1});
    MALLOY_CHECK_TRUE(r.trails().paths().empty() ||
                      r.trails().paths().begin()->second.positions.size() == 1);

    // To the end, by way of every kind of control again.
    r.step();
    r.set_speed_exponent(6, now);
    r.play(now);
    play_until(r, now, [&] { return r.state() != RunState::Running; });
    MALLOY_CHECK_EQ(r.state(), RunState::Finished);
    MALLOY_CHECK_EQ(r.tick(), end);
    MALLOY_CHECK_TRUE(state_of(r.world()) == states.back());
    MALLOY_CHECK_EQ(reports.str(), lines);

    // Finished holds: nothing moves it but a reset.
    r.play(now);
    now += 1.0;
    r.advance(now, std::nullopt);
    MALLOY_CHECK_FALSE(r.step());
    r.pause(now);
    MALLOY_CHECK_EQ(r.state(), RunState::Finished);
    MALLOY_CHECK_EQ(r.tick(), end);

    // The plots end at the last tick, and hold its readout.
    const run::History& h = r.history();
    MALLOY_CHECK_EQ(h.ticks().front(), std::uint64_t{0});
    MALLOY_CHECK_EQ(h.ticks().back(), end);
    MALLOY_CHECK_EQ(h.channels().front().label, std::string{"Total energy"});
    MALLOY_CHECK_TRUE(h.channels().front().values.back() == run::readout(plain).energy);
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

// Two things bodies() does not hold, and a reset must still restore: the
// thermal walls' generator and the rigid solver's warm start.
int test_reset_restores_hidden_state()
{
    const run::Scenario gas = parsed("type particles3d\ndt 0.01\nsteps 900\noutput_every 0\n"
                                     "bounds3 -1 -1 -1 1 1.5 1\nwall_temperature min_x 2.0\n"
                                     "wall_temperature max_y 0.5\nseed 18446744073709551615\n"
                                     "lattice3 2 3 2 1.0 0.05 1.0\n");
    Run<malloy::particles::ParticleWorld3D> g{gas, run::make_particle3d_world, {}, 0.0};
    const std::uint64_t seeded = g.world().random_state();
    const auto run_to_end = [](auto& r) {
        while (r.step())
        {
        }
        return state_of(r.world());
    };
    const std::string first = run_to_end(g);
    MALLOY_CHECK_TRUE(g.world().random_state() != seeded); // it did draw
    g.reset(0.0);
    MALLOY_CHECK_EQ(g.world().random_state(), seeded);
    MALLOY_CHECK_TRUE(run_to_end(g) == first);

    run::Scenario stack = load("box_stack.scn");
    stack.steps = 800;
    Run<malloy::rigid::Rigid3DWorld> b{stack, run::make_rigid3d_world, {}, 0.0};
    const std::string settled = run_to_end(b);
    MALLOY_CHECK_FALSE(b.world().warm_contacts().empty());
    b.reset(0.0);
    MALLOY_CHECK_TRUE(b.world().warm_contacts().empty());
    MALLOY_CHECK_TRUE(run_to_end(b) == settled);
    return 0;
}

// A body flies out of the range whose square is finite, so a step fails. The
// run keeps the last good state, says which step failed, and resets.
int test_failed_step()
{
    const run::Scenario s = parsed("type nbody3d\ndt 1.0\nsteps 50\noutput_every 1\ng 0\n"
                                   "body3 2.0 1.0 2.0 3.0 0.5 0.0 0.0\n"
                                   "body3 1.0 1.0e154 0.0 0.0 1.0e153 0.0 0.0\n");
    MALLOY_CHECK_TRUE(run::validate(s) == malloy::sim_core::StepStatus::Ok);
    std::ostringstream reports;
    Run<malloy::nbody::NBody3DWorld> r{s, run::make_nbody3d_world, {{}, &reports, true}, 0.0};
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
    MALLOY_CHECK_EQ(r.world().tick_count(), std::uint64_t{3});

    // A selection is an index, so it still reads the right body after the
    // failed step swapped the world's buffers.
    const std::vector<run::Quantity> rows =
        run::inspect(r.world(), run::Entity{run::EntityKind::Body, 0});
    MALLOY_CHECK_NEAR(rows.at(0).components.at(0).value, 2.5, 0.0);

    // Failed holds, and only a reset leaves it.
    MALLOY_CHECK_FALSE(r.step());
    r.play(now);
    r.advance(now + 5.0, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{3});
    r.reset(now);
    MALLOY_CHECK_EQ(r.state(), RunState::Ready);
    MALLOY_CHECK_TRUE(r.failure() == malloy::sim_core::StepStatus::Ok);
    MALLOY_CHECK_TRUE(r.step());
    return 0;
}

// The clock and the samples in the corners the template runs do not reach.
int test_playback_details()
{
    const run::Scenario s = load("inclined_orbits.scn"); // dt 0.001, a sample every 6
    using Orbits = Run<malloy::nbody::NBody3DWorld>;

    // Play while playing is not a fresh start: the part of a step already
    // waited for is kept.
    Orbits twice{s, run::make_nbody3d_world, {}, 0.0};
    twice.play(0.0);
    twice.advance(0.0008, std::nullopt);
    MALLOY_CHECK_EQ(twice.tick(), std::uint64_t{0});
    twice.play(0.0008);
    twice.advance(0.0012, std::nullopt);
    MALLOY_CHECK_EQ(twice.tick(), std::uint64_t{1});

    // A single step is sampled although no sample is due at tick 1.
    Orbits stepped{s, run::make_nbody3d_world, {{}, nullptr, true}, 0.0};
    stepped.step();
    MALLOY_CHECK_EQ(stepped.history().ticks().back(), std::uint64_t{1});

    // At 64x the pacer's own cap is the one reached, and it too means behind.
    Orbits fastest{s, run::make_nbody3d_world, {}, 0.0};
    fastest.set_speed_exponent(6, 0.0);
    fastest.play(0.0);
    MALLOY_CHECK_EQ(s.steps, 12000);
    fastest.advance(0.18, std::nullopt); // owes 11520 steps, within a cap of 16000
    MALLOY_CHECK_FALSE(fastest.behind(0.2));
    run::Scenario longer = s;
    longer.steps = 40000;
    Orbits far{longer, run::make_nbody3d_world, {}, 0.0};
    far.set_speed_exponent(6, 0.0);
    far.play(0.0);
    far.advance(0.3, std::nullopt); // owes 19200
    MALLOY_CHECK_EQ(far.tick(), std::uint64_t{16000});
    MALLOY_CHECK_TRUE(far.behind(0.4));

    // A run that played to its end, or to a failure, still counts as playing,
    // so the viewer's restart key replays it; one that was paused does not.
    Orbits ended{s, run::make_nbody3d_world, {std::uint64_t{3}, nullptr, false}, 0.0};
    MALLOY_CHECK_TRUE(ended.paused());
    ended.play(0.0);
    ended.advance(1.0, std::nullopt);
    MALLOY_CHECK_EQ(ended.state(), RunState::Finished);
    MALLOY_CHECK_FALSE(ended.paused());
    ended.reset(1.0);
    MALLOY_CHECK_TRUE(ended.paused());

    // The readout is the current tick's, before and after a step and a reset.
    const double start = stepped.readout().momentum.x;
    MALLOY_CHECK_TRUE(start == run::readout(stepped.world()).momentum.x);
    stepped.step();
    MALLOY_CHECK_TRUE(stepped.readout().energy == run::readout(stepped.world()).energy);
    stepped.reset(0.0);
    MALLOY_CHECK_TRUE(stepped.readout().energy == run::readout(stepped.world()).energy);
    return 0;
}

int test_limits()
{
    const run::Scenario s = load("inclined_orbits.scn");
    using Orbits = Run<malloy::nbody::NBody3DWorld>;

    // --stop-at ends the run early, and never late.
    Orbits early{s, run::make_nbody3d_world, {std::uint64_t{7}, nullptr, true}, 0.0};
    early.play(0.0);
    early.advance(10.0, std::nullopt);
    MALLOY_CHECK_EQ(early.tick(), std::uint64_t{7});
    MALLOY_CHECK_EQ(early.state(), RunState::Finished);
    MALLOY_CHECK_EQ(early.history().ticks().back(), std::uint64_t{7}); // not a due tick
    Orbits late{s, run::make_nbody3d_world, {std::uint64_t{1000000}, nullptr, false}, 0.0};
    MALLOY_CHECK_EQ(late.end_tick(), static_cast<std::uint64_t>(s.steps));
    MALLOY_CHECK_EQ(late.history().size(), std::size_t{0}); // not asked for

    // No steps at all: finished from the start.
    run::Scenario still = s;
    still.steps = 0;
    const Orbits none{still, run::make_nbody3d_world, {}, 0.0};
    MALLOY_CHECK_EQ(none.state(), RunState::Finished);

    // A stall is not repaid: at most a quarter of a second's steps run, and the
    // run says it is behind for half a second.
    Orbits stalled{s, run::make_nbody3d_world, {}, 0.0};
    stalled.play(0.0);
    MALLOY_CHECK_FALSE(stalled.behind(0.0));
    stalled.advance(4.0, std::nullopt);
    MALLOY_CHECK_EQ(stalled.tick(), std::uint64_t{250});
    MALLOY_CHECK_TRUE(stalled.behind(4.4));
    MALLOY_CHECK_FALSE(stalled.behind(4.6));
    stalled.advance(4.0 + 10.4 * 0.001, std::nullopt);
    MALLOY_CHECK_EQ(stalled.tick(), std::uint64_t{260});
    stalled.reset(4.2);
    MALLOY_CHECK_FALSE(stalled.behind(4.3));

    // A frame out of real time stops after the step it is in, and is behind.
    Orbits slow{s, run::make_nbody3d_world, {}, 0.0};
    slow.play(0.0);
    slow.advance(0.2, 0.0);
    MALLOY_CHECK_TRUE(slow.tick() >= 1 && slow.tick() < 200);
    MALLOY_CHECK_TRUE(slow.behind(0.3));

    // Speed is clamped, labelled, and scales the steps due.
    slow.set_speed_exponent(99, 0.2);
    MALLOY_CHECK_EQ(slow.speed_exponent(), 6);
    slow.set_speed_exponent(-99, 0.2);
    MALLOY_CHECK_EQ(slow.speed_exponent(), -6);
    MALLOY_CHECK_EQ(viewer::speed_text(0), std::string{"1x"});
    MALLOY_CHECK_EQ(viewer::speed_text(6), std::string{"64x"});
    MALLOY_CHECK_EQ(viewer::speed_text(-2), std::string{"1/4x"});
    Orbits fast{s, run::make_nbody3d_world, {}, 0.0};
    fast.set_speed_exponent(3, 0.0);
    fast.play(0.0);
    fast.advance(0.0502, std::nullopt);
    MALLOY_CHECK_EQ(fast.tick(), std::uint64_t{401});
    return 0;
}

// Trails belong to the two types whose bodies are points, sampled on the plot
// interval, never per frame.
int test_trails()
{
    const run::Scenario s = load("inclined_orbits.scn"); // 12000 steps: every 6 ticks
    Run<malloy::nbody::NBody3DWorld> r{s, run::make_nbody3d_world, {{}, nullptr, true}, 0.0};
    r.play(0.0);
    r.advance(0.0205, std::nullopt);
    MALLOY_CHECK_EQ(r.tick(), std::uint64_t{20});
    MALLOY_CHECK_EQ(r.history().interval(), std::uint64_t{6});
    MALLOY_CHECK_EQ(r.trails().paths().size(), s.bodies3d.size());
    MALLOY_CHECK_EQ(r.trails().paths().begin()->second.positions.size(), std::size_t{4});
    MALLOY_CHECK_EQ(r.history().size(), std::size_t{4});

    const Run<malloy::springs::SpringWorld3D> springs{load("spring_tetrahedron.scn"),
                                                      run::make_spring3d_world, {}, 0.0};
    static_assert(!decltype(springs)::leaves_trails);
    MALLOY_CHECK_TRUE(springs.trails().paths().empty());
    return 0;
}
} // namespace

// The interface's logic, in interface_tests.cpp.
int run_interface_tests();

int main()
{
    if (test_same_states() != 0 || test_reset_restores_hidden_state() != 0 ||
        test_failed_step() != 0 || test_playback_details() != 0 || test_limits() != 0 ||
        test_trails() != 0 || run_interface_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_viewer_tests passed\n";
    return 0;
}
