#include <malloy/nbody/nbody.hpp>

#include <malloy/math/math.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <test_check.hpp>
#include <world_changes.hpp>

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

using malloy::math::distance;
using malloy::math::is_finite;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::nbody::Body2D;
using malloy::nbody::NBodySettings;
using malloy::nbody::NBodyWorld;
using malloy::nbody::center_of_mass;
using malloy::nbody::total_angular_momentum;
using malloy::nbody::total_energy;
using malloy::nbody::total_kinetic_energy;
using malloy::nbody::total_momentum;
using malloy::nbody::total_potential_energy;
using malloy::sim_core::SimulationSettings;
using malloy::sim_core::StepStatus;

int test_orbits(); // orbit_tests.cpp

namespace
{
// A valid two-body baseline: a normalized "sun" and a light "planet" placed on
// a near-circular orbit (v = sqrt(G*M/r) = 1 at r = 1). Matches the M5 demo.

NBodyWorld make_orbit_world()
{
    const SimulationSettings sim{0.001};
    const NBodySettings nbody{1.0, 1e-6};
    std::vector<Body2D> bodies = {
        Body2D{Vec2{0.0, 0.0}, Vec2{0.0, 0.0}, 1.0},  // sun
        Body2D{Vec2{1.0, 0.0}, Vec2{0.0, 1.0}, 1e-6}, // planet
    };
    return NBodyWorld{sim, nbody, std::move(bodies)};
}

std::vector<Body2D> two_unit_bodies()
{
    return {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0},
            Body2D{Vec2{1.0, 0.0}, Vec2{}, 1.0}};
}

// Bit-exact: -0.0 and 0.0 compare unequal, unlike == or a zero tolerance.
bool same_real_bits(Real a, Real b)
{
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

// The 2D acceleration loop as it was before issue #72: every ordered pair
// (i, j), i != j, summed for body i in ascending j. Kept here, in the test
// only, as the reference the unique-pair loop must reproduce bit for bit.
std::vector<Vec2> ordered_pair_accelerations(const std::vector<Body2D>& bodies,
                                             const NBodySettings& settings)
{
    const std::size_t count = bodies.size();
    std::vector<Vec2> accelerations(count);
    const Real g = settings.g;
    const Real softening_squared = settings.softening * settings.softening;
    for (std::size_t i = 0; i < count; ++i)
    {
        for (std::size_t j = 0; j < count; ++j)
        {
            if (i == j)
            {
                continue;
            }
            const Real coupling = g * bodies[j].mass;
            if (coupling == Real{0})
            {
                continue;
            }
            const Vec2 delta = bodies[j].position - bodies[i].position;
            const Real r2 = malloy::math::dot(delta, delta) + softening_squared;
            if (!(r2 > Real{0}))
            {
                continue;
            }
            const Real inv_r = Real{1} / std::sqrt(r2);
            const Real inv_r3 = inv_r * inv_r * inv_r;
            accelerations[i] += coupling * delta * inv_r3;
        }
    }
    return accelerations;
}

bool same_bits(const Vec2& a, const Vec2& b)
{
    return same_real_bits(a.x, b.x) && same_real_bits(a.y, b.y);
}

// A small deterministic generator (splitmix64), so the configurations below
// are the same on every platform and in every run.
struct SplitMix64
{
    std::uint64_t state;
    std::uint64_t next()
    {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    // Uniform in [-1, 1), from the top 53 bits.
    Real unit()
    {
        return static_cast<Real>(next() >> 11) * 0x1.0p-52 - Real{1};
    }
};

} // namespace

int main()
{
    const Real eps = 1e-12;
    const Real inf = std::numeric_limits<Real>::infinity();
    const Real nan = std::numeric_limits<Real>::quiet_NaN();

    // --- Settings validation: dt <= 0 is InvalidSettings, no state change. ---
    {
        NBodyWorld zero_dt{SimulationSettings{0.0}, NBodySettings{1.0, 1e-6}, two_unit_bodies()};
        MALLOY_CHECK_TRUE(zero_dt.step().status == StepStatus::InvalidSettings);
        MALLOY_CHECK_EQ(zero_dt.tick_count(), std::uint64_t{0});

        NBodyWorld neg_dt{SimulationSettings{-0.001}, NBodySettings{1.0, 1e-6}, two_unit_bodies()};
        MALLOY_CHECK_TRUE(neg_dt.step().status == StepStatus::InvalidSettings);
    }

    // --- G < 0 is InvalidSettings. ---
    {
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{-1.0, 1e-6}, two_unit_bodies()};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
    }

    // --- softening < 0 is InvalidSettings. ---
    {
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, -1e-6}, two_unit_bodies()};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
    }

    // --- mass <= 0 is InvalidState. ---
    {
        std::vector<Body2D> zero_mass = {Body2D{Vec2{}, Vec2{}, 0.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, zero_mass};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidState);

        std::vector<Body2D> neg_mass = {Body2D{Vec2{}, Vec2{}, -1.0}};
        NBodyWorld w2{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, neg_mass};
        MALLOY_CHECK_TRUE(w2.step().status == StepStatus::InvalidState);
    }

    // --- non-finite position is InvalidState. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{inf, 0.0}, Vec2{}, 1.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, b};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidState);
    }

    // --- non-finite velocity is InvalidState. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{}, Vec2{nan, 0.0}, 1.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, b};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidState);
    }

    // --- A single body feels zero acceleration. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{3.0, -2.0}, Vec2{}, 5.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, b};
        const auto acc = w.compute_accelerations();
        MALLOY_CHECK_EQ(acc.size(), std::size_t{1});
        MALLOY_CHECK_VEC2_NEAR(acc[0], Vec2(0.0, 0.0), eps);
    }

    // --- Coincident bodies do not produce NaN when softening > 0. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0},
                                 Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-3}, b};
        const auto acc = w.compute_accelerations();
        MALLOY_CHECK_TRUE(is_finite(acc[0]));
        MALLOY_CHECK_TRUE(is_finite(acc[1]));
    }

    // --- Pairwise force symmetry: m_a * a_a == -(m_b * a_b). ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 2.0},
                                 Body2D{Vec2{1.5, 0.5}, Vec2{}, 3.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, b};
        const auto acc = w.compute_accelerations();
        const Vec2 force_a = 2.0 * acc[0];
        const Vec2 force_b = 3.0 * acc[1];
        MALLOY_CHECK_VEC2_NEAR(force_a, -force_b, eps);
    }

    // --- Determinism: identical worlds stepped identically end identical. ---
    {
        NBodyWorld a = make_orbit_world();
        NBodyWorld b = make_orbit_world();
        for (int i = 0; i < 100; ++i)
        {
            MALLOY_CHECK_TRUE(a.step().ok());
            MALLOY_CHECK_TRUE(b.step().ok());
        }
        MALLOY_CHECK_EQ(a.tick_count(), std::uint64_t{100});

        const auto& bodies_a = a.bodies();
        const auto& bodies_b = b.bodies();
        MALLOY_CHECK_EQ(bodies_a.size(), bodies_b.size());
        for (std::size_t i = 0; i < bodies_a.size(); ++i)
        {
            MALLOY_CHECK_VEC2_NEAR(bodies_a[i].position, bodies_b[i].position, eps);
            MALLOY_CHECK_VEC2_NEAR(bodies_a[i].velocity, bodies_b[i].velocity, eps);
        }
    }

    // --- Near-circular orbit: the radius stays close to 1 over a short run. ---
    {
        NBodyWorld w = make_orbit_world();
        // Issue #19: what is left of the deviation has a closed form, and it is
        // nearly all physics.
        //
        // The launch speed is 1 and the circular one is sqrt(G M / R), with
        // M = 1.000001 for the pair, so the true orbit dips inward by
        // 1e-6 (1 - cos t). The step adds its own part: half a move on each side
        // of one full kick follows, to second order, the orbit of a nearby energy
        //
        //     H - (dt^2/24) v.V''.v + (dt^2/12) |grad V|^2
        //
        // (docs/04, How gravity and charges step). On this orbit that is an extra outward pull of dt^2/8,
        // and so a rise of (dt^2/8)(1 - cos t). Together
        //
        //     r - 1 = -(1e-6 - dt^2/8)(1 - cos t) = -4.02e-7 at t = 1,
        //
        // of which the step's share is 5.7e-8. Before the half moves, the stored
        // velocity was half a step behind the position and the same run wobbled by
        // 4.2e-4. The next terms are about (1e-6)^2 and dt^4, 1e-12 and smaller,
        // and the softening is 1.5e-12.
        const Real dt = w.simulation_settings().dt;
        for (int i = 1; i <= 1000; ++i)
        {
            MALLOY_CHECK_TRUE(w.step().ok());
            const auto& bodies = w.bodies();
            const Real radius = distance(bodies[1].position, bodies[0].position);
            const Real expected =
                -(Real{1e-6} - dt * dt / 8.0) * (1.0 - std::cos(static_cast<Real>(i) * dt));
            MALLOY_CHECK_NEAR(radius - 1.0, expected, 1e-11);
        }
    }

    // --- The step is SECOND order (issue #19): on an eccentric orbit, halving dt
    //     divides the position error by four. The orbit is the exact Kepler one,
    //     so this also says the answer is the right one. Started at the closest
    //     point, where a lag between the stored velocity and position would do the
    //     most harm: the step before this one was first order, which divides by
    //     two, and its error at the coarsest dt here was 74 times larger. ---
    {
        const Real e = 0.5;
        const Real t_end = 8.0; // about 1.3 turns; a turn is 2 pi
        // Kepler's equation, M = E - e sin E, by Newton's method.
        Real big_e = t_end;
        for (int i = 0; i < 50; ++i)
        {
            big_e -= (big_e - e * std::sin(big_e) - t_end) / (1.0 - e * std::cos(big_e));
        }
        const Vec2 exact{std::cos(big_e) - e, std::sqrt(1.0 - e * e) * std::sin(big_e)};

        bool every_step_ok = true;
        const auto error_at = [&](int steps) {
            // Two equal halves of a unit mass, so both of them move and the pull
            // on each is checked. The separation follows the unit Kepler orbit.
            const Vec2 r0{1.0 - e, 0.0};
            const Vec2 v0{0.0, std::sqrt((1.0 + e) / (1.0 - e))};
            NBodyWorld w{SimulationSettings{t_end / static_cast<Real>(steps)},
                         NBodySettings{1.0, 0.0},
                         {Body2D{r0 * -0.5, v0 * -0.5, 0.5}, Body2D{r0 * 0.5, v0 * 0.5, 0.5}}};
            for (int i = 0; i < steps; ++i)
            {
                every_step_ok = w.step().ok() && every_step_ok;
            }
            return distance(w.bodies()[1].position - w.bodies()[0].position, exact);
        };
        const Real coarse = error_at(2000);
        const Real fine = error_at(4000);
        const Real finer = error_at(8000);
        MALLOY_CHECK_TRUE(every_step_ok);
        // A loose bound, which the first-order step's 1.4e-2 fails. The ratios
        // carry the claim.
        MALLOY_CHECK_TRUE(coarse < 1e-3);
        MALLOY_CHECK_NEAR(coarse / fine, 4.0, 0.05);
        MALLOY_CHECK_NEAR(fine / finer, 4.0, 0.05);
    }

    // --- The step is its own reverse: turn every velocity round and the same
    //     number of steps leads back to the start, to rounding. This is what
    //     keeps the energy from drifting, and it needs the two half moves to be
    //     equal and the pull to be taken between them. ---
    {
        const std::vector<Body2D> start = {
            Body2D{Vec2{1.0, -0.5}, Vec2{0.1, 0.4}, 1.5},
            Body2D{Vec2{-1.25, 0.75}, Vec2{-0.3, -0.1}, 2.0},
            Body2D{Vec2{0.25, 1.75}, Vec2{0.5, -0.2}, 0.75}};
        NBodyWorld there{SimulationSettings{0.01}, NBodySettings{1.0, 0.1}, start};
        for (int i = 0; i < 300; ++i)
        {
            MALLOY_CHECK_TRUE(there.step().ok());
        }
        std::vector<Body2D> turned = there.bodies();
        for (Body2D& body : turned)
        {
            body.velocity = -body.velocity;
        }
        NBodyWorld back{SimulationSettings{0.01}, NBodySettings{1.0, 0.1}, turned};
        for (int i = 0; i < 300; ++i)
        {
            MALLOY_CHECK_TRUE(back.step().ok());
        }
        for (std::size_t i = 0; i < start.size(); ++i)
        {
            MALLOY_CHECK_VEC2_NEAR(back.bodies()[i].position, start[i].position, 1e-11);
            MALLOY_CHECK_VEC2_NEAR(back.bodies()[i].velocity, -start[i].velocity, 1e-11);
        }

        // And nothing is remembered outside the bodies: a world built from the
        // bodies of a run goes on exactly as the run does.
        NBodyWorld again{SimulationSettings{0.01}, NBodySettings{1.0, 0.1}, there.bodies()};
        for (int i = 0; i < 100; ++i)
        {
            MALLOY_CHECK_TRUE(there.step().ok());
            MALLOY_CHECK_TRUE(again.step().ok());
        }
        for (std::size_t i = 0; i < start.size(); ++i)
        {
            MALLOY_CHECK_VEC2_NEAR(again.bodies()[i].position, there.bodies()[i].position, 0.0);
            MALLOY_CHECK_VEC2_NEAR(again.bodies()[i].velocity, there.bodies()[i].velocity, 0.0);
        }
    }

    // --- Specific orbital energy: known value, then approximate conservation. ---
    {
        const Body2D sun{Vec2{0.0, 0.0}, Vec2{0.0, 0.0}, 1.0};
        const Body2D planet{Vec2{1.0, 0.0}, Vec2{0.0, 1.0}, 1e-6};
        MALLOY_CHECK_NEAR(malloy::nbody::specific_orbital_energy(sun, planet, 1.0),
                          -0.500001, 1e-9);

        NBodyWorld w = make_orbit_world();
        const Real initial_energy =
            malloy::nbody::specific_orbital_energy(w.bodies()[0], w.bodies()[1], 1.0);
        for (int i = 0; i < 1000; ++i)
        {
            MALLOY_CHECK_TRUE(w.step().ok());
        }
        const Real final_energy =
            malloy::nbody::specific_orbital_energy(w.bodies()[0], w.bodies()[1], 1.0);
        MALLOY_CHECK_NEAR(final_energy, initial_energy, 0.01);
    }

    // --- System diagnostics: known values for a hand-computed configuration. ---
    {
        const std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{1.0, 0.0}, 2.0},
                                       Body2D{Vec2{4.0, 0.0}, Vec2{0.0, 2.0}, 3.0}};
        MALLOY_CHECK_NEAR(total_kinetic_energy(b), 7.0, 1e-9);
        MALLOY_CHECK_NEAR(total_potential_energy(b, 1.0, 0.0), -1.5, 1e-9);
        MALLOY_CHECK_NEAR(total_energy(b, 1.0, 0.0), 5.5, 1e-9);
        MALLOY_CHECK_VEC2_NEAR(total_momentum(b), Vec2(2.0, 6.0), 1e-9);
        MALLOY_CHECK_VEC2_NEAR(center_of_mass(b), Vec2(2.4, 0.0), 1e-9);
        MALLOY_CHECK_NEAR(total_angular_momentum(b), 24.0, 1e-9);
    }

    // --- N>2 conservation: a rotating equilateral triangle (Lagrange config)
    //     keeps its conserved quantities bounded across a run; linear momentum
    //     is held to machine precision. ---
    {
        const Real omega = 0.75984;
        const std::vector<Body2D> triangle = {
            Body2D{Vec2{1.0, 0.0}, Vec2{0.0, omega}, 1.0},
            Body2D{Vec2{-0.5, 0.8660254}, Vec2{-0.8660254 * omega, -0.5 * omega}, 1.0},
            Body2D{Vec2{-0.5, -0.8660254}, Vec2{0.8660254 * omega, -0.5 * omega}, 1.0}};
        NBodyWorld world{SimulationSettings{0.001}, NBodySettings{1.0, 0.001}, triangle};

        const Real energy0 = total_energy(world.bodies(), 1.0, 0.001);
        const Vec2 momentum0 = total_momentum(world.bodies());
        const Real angular0 = total_angular_momentum(world.bodies());

        for (int i = 0; i < 1000; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }

        MALLOY_CHECK_VEC2_NEAR(total_momentum(world.bodies()), momentum0, 1e-9);

        // These two were both asserted at 0.02, which is far looser than the
        // errors they are measuring and left them unable to fail.
        //
        // Energy is not conserved by this integrator, but it does not drift
        // either: it swings about a nearby quantity that is kept, which differs
        // from it by terms of about dt^2 / 10. Those are constant on a circle, so
        // only the triangle's small wobble, 2.4e-5, shows: about 2.4e-12.
        // Measured here: 4.1e-13.
        MALLOY_CHECK_NEAR(total_energy(world.bodies(), 1.0, 0.001), energy0, 1e-11);

        // Angular momentum is EXACT for this integrator, to all orders in dt,
        // and not merely accurate. For pairwise central forces the (i,j) and
        // (j,i) torque contributions are x_i x x_j and x_j x x_i, which cancel
        // identically; softening does not break that because it changes only
        // the magnitude. So the only error possible is floating-point rounding,
        // and the measured value is 1.3e-15 on a quantity of order 2.3, about
        // 8 ulp. At the old 0.02 the integrator could have been replaced with
        // one that is not symplectic at all and this would still have passed.
        MALLOY_CHECK_NEAR(total_angular_momentum(world.bodies()), angular0, 1e-12);
    }

    // --- Issue #2: coincident bodies with softening == 0 stay finite. The
    //     inverse-cube law is undefined there, so the pair contributes nothing
    //     rather than producing NaN. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0},
                                 Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 0.0}, b};
        const auto acc = w.compute_accelerations();
        MALLOY_CHECK_VEC2_NEAR(acc[0], Vec2(0.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(acc[1], Vec2(0.0, 0.0), eps);

        // The energy diagnostics must be finite for the same configuration, and
        // must use the same guard so force and energy stay consistent.
        MALLOY_CHECK_NEAR(total_potential_energy(w.bodies(), 1.0, 0.0), 0.0, eps);
        MALLOY_CHECK_TRUE(is_finite(total_energy(w.bodies(), 1.0, 0.0)));

        // A full step must leave every body finite and report success.
        MALLOY_CHECK_TRUE(w.step().ok());
        MALLOY_CHECK_TRUE(is_finite(w.bodies()[0].position));
        MALLOY_CHECK_TRUE(is_finite(w.bodies()[0].velocity));
        MALLOY_CHECK_TRUE(is_finite(w.bodies()[1].position));
        MALLOY_CHECK_TRUE(is_finite(w.bodies()[1].velocity));
    }

    // --- Issue #2: g == 0 is legal and means no gravity, so coincident bodies
    //     must give exactly zero acceleration rather than 0 * inf. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0},
                                 Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{0.0, 0.0}, b};
        const auto acc = w.compute_accelerations();
        MALLOY_CHECK_VEC2_NEAR(acc[0], Vec2(0.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(acc[1], Vec2(0.0, 0.0), eps);
        // specific_orbital_energy has no potential term when g == 0, so it must
        // not evaluate 0/0 for a coincident pair either.
        const Real e = malloy::nbody::specific_orbital_energy(b[0], b[1], 0.0);
        MALLOY_CHECK_NEAR(e, 0.0, eps);
    }

    // --- Issue #49: g == 0 means no gravity at ANY separation, not only at
    //     exact coincidence. Below about 1.8e-103, 1/r^3 overflows to +inf, and
    //     a zero coupling times inf is NaN, so two bodies 1e-110 apart failed
    //     the step with g == 0. A pair is now skipped when its coupling g m_j
    //     is exactly zero, before 1/r^3 is formed.
    //
    //     The two move side by side, so they are still that close at the middle
    //     of the step, where the pull is taken. ---
    {
        const Real gap = 1e-110; // r^3 underflows, so 1/r^3 is +inf
        const std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{0.0, 1.0}, 1.0},
                                       Body2D{Vec2{gap, 0.0}, Vec2{0.0, 1.0}, 1.0}};

        NBodyWorld off{SimulationSettings{0.01}, NBodySettings{0.0, 0.0}, b};
        const auto acc = off.compute_accelerations();
        MALLOY_CHECK_VEC2_NEAR(acc[0], Vec2(0.0, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(acc[1], Vec2(0.0, 0.0), 0.0);
        MALLOY_CHECK_TRUE(off.step().ok());
        // Free flight: the velocities are untouched, the positions move by v dt.
        MALLOY_CHECK_VEC2_NEAR(off.bodies()[0].velocity, Vec2(0.0, 1.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(off.bodies()[1].velocity, Vec2(0.0, 1.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(off.bodies()[0].position, Vec2(0.0, 0.01), 0.0);

        // The skip is for a ZERO coupling only. Real gravity at this range is
        // a force too large to represent, and the step still fails and rolls
        // back, as any other non-finite step does.
        NBodyWorld on{SimulationSettings{0.01}, NBodySettings{1.0, 0.0}, b};
        MALLOY_CHECK_TRUE(on.step().status == StepStatus::InvalidState);
        MALLOY_CHECK_VEC2_NEAR(on.bodies()[1].position, Vec2(gap, 0.0), 0.0);
        MALLOY_CHECK_EQ(on.tick_count(), std::uint64_t{0});
    }

    // --- Issues #8 and #19: two hand-computable steps pin the order of the step,
    //     with no tolerance. Every number here is exact in binary.
    //
    //     From rest: two unit masses 1 apart with G = 1 pull with a = (+-1, 0), so
    //     with dt = 0.5 the velocities become (+-0.5, 0) and the positions move by
    //     a dt^2 / 2 = 0.125, which is the true answer for a steady pull. Moving by
    //     the whole new velocity would give 0.25, and by the old one 0.
    //
    //     Moving toward each other at 1 from 3 apart, with dt = 1: half a step
    //     leaves them 2 apart, so the pull is 1/4 and not the 1/9 of the start,
    //     the velocities become (+-1.25, 0), and the second half adds 0.625. ---
    {
        NBodyWorld w{SimulationSettings{0.5}, NBodySettings{1.0, 0.0}, two_unit_bodies()};
        MALLOY_CHECK_TRUE(w.step().ok());
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].velocity, Vec2(0.5, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[1].velocity, Vec2(-0.5, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].position, Vec2(0.125, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[1].position, Vec2(0.875, 0.0), 0.0);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{1});

        NBodyWorld m{SimulationSettings{1.0}, NBodySettings{1.0, 0.0},
                     {Body2D{Vec2{0.0, 0.0}, Vec2{1.0, 0.0}, 1.0},
                      Body2D{Vec2{3.0, 0.0}, Vec2{-1.0, 0.0}, 1.0}}};
        MALLOY_CHECK_TRUE(m.step().ok());
        MALLOY_CHECK_VEC2_NEAR(m.bodies()[0].velocity, Vec2(1.25, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(m.bodies()[1].velocity, Vec2(-1.25, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(m.bodies()[0].position, Vec2(1.125, 0.0), 0.0);
        MALLOY_CHECK_VEC2_NEAR(m.bodies()[1].position, Vec2(1.875, 0.0), 0.0);
    }

    // --- Issue #8: pin the acceleration MAGNITUDE, not just its symmetry.
    //     Force symmetry alone survives a dropped G, a wrong inverse power, and
    //     even a sign flip, so assert exact known values instead. ---
    {
        // m=2 at the origin, m=3 at (1,0), G=2, no softening.
        // a0 = G*m1/r^2 = 2*3 = 6 toward +x; a1 = G*m0/r^2 = 2*2 = 4 toward -x.
        std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 2.0},
                                 Body2D{Vec2{1.0, 0.0}, Vec2{}, 3.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{2.0, 0.0}, b};
        const auto acc = w.compute_accelerations();
        MALLOY_CHECK_VEC2_NEAR(acc[0], Vec2(6.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(acc[1], Vec2(-4.0, 0.0), eps);
    }

    // --- Issue #8: softening enters the denominator SQUARED (docs/04). With
    //     r = 1 and softening = 2, r2 = 1 + 4 = 5, so |a| = 5^-1.5. If softening
    //     were added unsquared, r2 would be 3 and |a| would be 3^-1.5. ---
    {
        std::vector<Body2D> b = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1.0},
                                 Body2D{Vec2{1.0, 0.0}, Vec2{}, 1.0}};
        NBodyWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 2.0}, b};
        const auto acc = w.compute_accelerations();
        MALLOY_CHECK_VEC2_NEAR(acc[0], Vec2(0.0894427190999916, 0.0), 1e-15);
        MALLOY_CHECK_VEC2_NEAR(acc[1], Vec2(-0.0894427190999916, 0.0), 1e-15);
    }

    // --- Issue #8: exercise the second half of the angular-momentum formula.
    //     Every existing case has position.y * velocity.x == 0, so the
    //     "- y*vx" term never contributes and could be deleted undetected.
    //     Bodies are built as named locals because the check macros are
    //     function-like and would split a braced initializer on its commas. ---
    {
        // Single body at (0,1) moving along +x: L = m(x*vy - y*vx) = -2.
        const std::vector<Body2D> spin_y = {Body2D{Vec2{0.0, 1.0}, Vec2{2.0, 0.0}, 1.0}};
        MALLOY_CHECK_NEAR(total_angular_momentum(spin_y), -2.0, eps);

        // Both terms nonzero and of opposite sign: L = 1*(2*3 - 4*5) = -14.
        const std::vector<Body2D> spin_both = {Body2D{Vec2{2.0, 4.0}, Vec2{5.0, 3.0}, 1.0}};
        MALLOY_CHECK_NEAR(total_angular_momentum(spin_both), -14.0, eps);
    }

    // --- Issue #8: the is_finite clauses in validation were never exercised.
    //     inf >= 0 is true, so without them an infinite G or mass passes
    //     validation and silently turns the whole world into NaN. ---
    {
        const Body2D good{Vec2{1.0, 2.0}, Vec2{3.0, 4.0}, 1.0};
        const Body2D inf_mass{Vec2{}, Vec2{}, inf};
        const Body2D neg_inf_mass{Vec2{}, Vec2{}, -inf};
        const Body2D nan_mass{Vec2{}, Vec2{}, nan};
        const Body2D inf_position{Vec2{inf, 0.0}, Vec2{}, 1.0};
        const Body2D nan_velocity{Vec2{}, Vec2{0.0, nan}, 1.0};

        MALLOY_CHECK_TRUE(good.is_valid());
        MALLOY_CHECK_FALSE(inf_mass.is_valid());
        MALLOY_CHECK_FALSE(neg_inf_mass.is_valid());
        MALLOY_CHECK_FALSE(nan_mass.is_valid());
        MALLOY_CHECK_FALSE(inf_position.is_valid());
        MALLOY_CHECK_FALSE(nan_velocity.is_valid());

        const NBodySettings no_gravity{0.0, 0.0}; // G = 0 is legal
        const NBodySettings inf_g{inf, 0.0};
        const NBodySettings nan_g{nan, 0.0};
        const NBodySettings inf_softening{1.0, inf};
        const NBodySettings nan_softening{1.0, nan};

        MALLOY_CHECK_TRUE(no_gravity.is_valid());
        MALLOY_CHECK_FALSE(inf_g.is_valid());
        MALLOY_CHECK_FALSE(nan_g.is_valid());
        MALLOY_CHECK_FALSE(inf_softening.is_valid());
        MALLOY_CHECK_FALSE(nan_softening.is_valid());

        // And end to end, so the rule is enforced where it matters.
        NBodyWorld w{SimulationSettings{0.001}, inf_g, two_unit_bodies()};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});
    }

    // --- Issue #3: a step that produces non-finite state must report failure
    //     and roll back, not return Ok. Overflow reaches here even when every
    //     input was finite and passed validate(). ---
    {
        // g * mass overflows to infinity: 1e10 * 1e300 exceeds the range of
        // double, so the acceleration is non-finite even though both bodies and
        // both settings are individually valid.
        const std::vector<Body2D> before = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1e300},
                                            Body2D{Vec2{1.0, 0.0}, Vec2{}, 1e300}};
        NBodyWorld w{SimulationSettings{1e10}, NBodySettings{1e10, 1.0}, before};
        MALLOY_CHECK_TRUE(w.validate() == StepStatus::Ok); // the inputs are fine

        const auto result = w.step();
        MALLOY_CHECK_TRUE(result.status == StepStatus::InvalidState);
        MALLOY_CHECK_FALSE(result.ok());

        // Rolled back: the documented "state is left unchanged on failure"
        // contract has to hold for a failure detected after the update too.
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});
        for (std::size_t i = 0; i < before.size(); ++i)
        {
            MALLOY_CHECK_VEC2_NEAR(w.bodies()[i].position, before[i].position, 0.0);
            MALLOY_CHECK_VEC2_NEAR(w.bodies()[i].velocity, before[i].velocity, 0.0);
        }
    }

    // --- Issue #99: a failed step swaps the live body buffer with the
    //     snapshot. The accessor still reports the rolled-back pre-step
    //     state. Pointers taken from bodies() before the step are not
    //     reused; the test re-reads through the accessor. ---
    {
        const std::vector<Body2D> before = {Body2D{Vec2{0.0, 0.0}, Vec2{}, 1e300},
                                            Body2D{Vec2{1.0, 0.0}, Vec2{}, 1e300}};
        NBodyWorld w{SimulationSettings{1e10}, NBodySettings{1e10, 1.0}, before};
        MALLOY_CHECK_TRUE(w.validate() == StepStatus::Ok);

        const std::vector<Body2D>& live = w.bodies();
        const Body2D* cached = live.data();
        MALLOY_CHECK_TRUE(cached == w.bodies().data());
        MALLOY_CHECK_EQ(live.size(), before.size());

        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidState);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});

        MALLOY_CHECK_TRUE(&w.bodies() == &live);
        MALLOY_CHECK_EQ(w.bodies().size(), before.size());
        for (std::size_t i = 0; i < before.size(); ++i)
        {
            MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].position.x, before[i].position.x));
            MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].position.y, before[i].position.y));
            MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].velocity.x, before[i].velocity.x));
            MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].velocity.y, before[i].velocity.y));
            MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].mass, before[i].mass));
        }
        (void)cached;
    }

    // --- Issue #3: a normal step is unaffected by the post-check. ---
    {
        NBodyWorld w{SimulationSettings{0.5}, NBodySettings{1.0, 0.0}, two_unit_bodies()};
        MALLOY_CHECK_TRUE(w.step().ok());
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{1});
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].position, Vec2(0.125, 0.0), eps);
    }

    // --- Elapsed simulation time comes from malloy_time, so it is ticks * dt
    //     rather than an accumulated sum and cannot drift. dt = 0.1 is chosen
    //     because accumulating it ten times does NOT give exactly 1.0. ---
    {
        NBodyWorld w{SimulationSettings{0.1}, NBodySettings{1.0, 1e-6},
                     two_unit_bodies()};
        MALLOY_CHECK_NEAR(w.elapsed_time(), 0.0, 0.0); // exact before any step
        for (int i = 0; i < 10; ++i)
        {
            MALLOY_CHECK_TRUE(w.step().ok());
        }
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{10});
        MALLOY_CHECK_NEAR(w.elapsed_time(), 1.0, 1e-17);
    }
    {
        // An unusable dt leaves both at zero rather than reporting a bogus time.
        NBodyWorld w{SimulationSettings{0.0}, NBodySettings{1.0, 1e-6},
                     two_unit_bodies()};
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});
        MALLOY_CHECK_NEAR(w.elapsed_time(), 0.0, 0.0);
    }

    // --- The settings accessors are public API and were untested. Trivial, but
    //     a getter returning the wrong member is exactly the kind of thing only
    //     a test catches. ---
    {
        const SimulationSettings sim{0.0025};
        const NBodySettings nb{2.5, 0.125};
        NBodyWorld w{sim, nb, two_unit_bodies()};
        MALLOY_CHECK_NEAR(w.simulation_settings().dt, 0.0025, eps);
        MALLOY_CHECK_NEAR(w.nbody_settings().g, 2.5, eps);
        MALLOY_CHECK_NEAR(w.nbody_settings().softening, 0.125, eps);
    }

    // --- The FORCE side of the softening contract is pinned above. The
    //     ENERGY side was not: every existing call uses either softening 0 or a
    //     softening so much smaller than the separation that dropping it shifts
    //     the result by about 3e-7, under tolerances of 0.02.
    //
    //     diagnostics.hpp states the point of this function: it uses the same
    //     softening as the integrator so that total_energy is a quantity the
    //     dynamics conserve. Here softening is comparable to the separation, so
    //     dropping it is unmissable: r = sqrt(9 + 16) = 5 exactly, not 3. ---
    {
        const std::vector<Body2D> b = {Body2D{Vec2{1.0, -1.0}, Vec2{}, 2.0},
                                       Body2D{Vec2{4.0, -1.0}, Vec2{}, 3.0}};
        // U = -g m1 m2 / r = -(1.5)(2)(3)/5
        MALLOY_CHECK_NEAR(total_potential_energy(b, 1.5, 4.0), -1.8, eps);
        // Unsoftened the same pair would give -(1.5)(2)(3)/3 = -3.
        MALLOY_CHECK_NEAR(total_potential_energy(b, 1.5, 0.0), -3.0, eps);
    }

    // --- Issue #17: a softening large enough that its SQUARE overflows is
    //     refused, in both domains that have one.
    //
    //     It has to be refused rather than tolerated, because the failure is
    //     invisible in every diagnostic. A squared softening of infinity makes
    //     every separation infinite, so every force is exactly zero and every
    //     potential is exactly zero, and a simulation in which nothing happens
    //     conserves everything perfectly. Measured before the fix: two like
    //     charges that should fly apart sat still for 2000 steps while the
    //     energy column read 0.00000000e+00, when the correct value was 0.5. ---
    {
        NBodySettings ok;
        ok.softening = 1.0e154; // squares to 1e308, still finite
        MALLOY_CHECK_TRUE(ok.is_valid());

        NBodySettings over;
        over.softening = 1.4e154; // squares to just over DBL_MAX
        MALLOY_CHECK_FALSE(over.is_valid());

        NBodySettings absurd;
        absurd.softening = 1.0e200;
        MALLOY_CHECK_FALSE(absurd.is_valid());

        // Still refused for the older reasons.
        NBodySettings negative;
        negative.softening = -1.0;
        MALLOY_CHECK_FALSE(negative.is_valid());
        NBodySettings not_finite;
        not_finite.softening = inf;
        MALLOY_CHECK_FALSE(not_finite.is_valid());
    }

    // --- Issue #16: a position or velocity whose SQUARE overflows is refused.
    //     Finite is not enough. Everything that squares a vector reaches
    //     infinity above about 1.34e154, so accepting state up to 1.8e308 left
    //     a window in which a world validated clean while every energy it
    //     reported was inf. ---
    {
        const Real too_big = 1.4e154; // finite, and its square is not
        MALLOY_CHECK_TRUE((Body2D{Vec2{1.0, 2.0}, Vec2{}, 1.0}.is_valid()));
        MALLOY_CHECK_FALSE((Body2D{Vec2{too_big, 0.0}, Vec2{}, 1.0}.is_valid()));
        MALLOY_CHECK_FALSE((Body2D{Vec2{}, Vec2{0.0, too_big}, 1.0}.is_valid()));
    }

    // --- Issue #72: the 2D world visits each unordered pair once, and gives
    //     bit-identical results to the former loop over ordered pairs. Each
    //     body still sums its partners in ascending index, and each side uses
    //     the same expression, so positions, velocities and accelerations must
    //     agree in every bit after hundreds of steps. ---
    {
        const auto compare_with_ordered_pairs = [](const std::vector<Body2D>& start,
                                                   const NBodySettings& settings,
                                                   int steps) -> bool {
            const Real dt = 0.001;
            NBodyWorld world{SimulationSettings{dt}, settings, start};
            std::vector<Body2D> reference = start;
            for (int step = 0; step < steps; ++step)
            {
                const std::vector<Vec2> from_world = world.compute_accelerations();
                const std::vector<Vec2> from_reference =
                    ordered_pair_accelerations(world.bodies(), settings);
                if (from_world.size() != from_reference.size())
                {
                    return false;
                }
                for (std::size_t k = 0; k < from_world.size(); ++k)
                {
                    if (!same_bits(from_world[k], from_reference[k]))
                    {
                        return false;
                    }
                }
                if (!world.step().ok())
                {
                    return false;
                }
                // The reference takes the same step, half the move on each side of
                // the kick, with the accelerations of the ordered-pair loop.
                const Real half = dt * Real{0.5};
                for (std::size_t k = 0; k < reference.size(); ++k)
                {
                    reference[k].position += reference[k].velocity * half;
                }
                const std::vector<Vec2> a = ordered_pair_accelerations(reference, settings);
                for (std::size_t k = 0; k < reference.size(); ++k)
                {
                    reference[k].velocity += a[k] * dt;
                }
                for (std::size_t k = 0; k < reference.size(); ++k)
                {
                    reference[k].position += reference[k].velocity * half;
                }
                for (std::size_t k = 0; k < reference.size(); ++k)
                {
                    const Body2D& w = world.bodies()[k];
                    if (!same_bits(w.position, reference[k].position) ||
                        !same_bits(w.velocity, reference[k].velocity))
                    {
                        return false;
                    }
                }
            }
            return true;
        };

        SplitMix64 rng{0x72};
        for (int config = 0; config < 24; ++config)
        {
            const std::size_t count = 5 + static_cast<std::size_t>(rng.next() % 28);
            std::vector<Body2D> bodies;
            for (std::size_t k = 0; k < count; ++k)
            {
                // Irregular masses over six orders of magnitude, and positions
                // spread over several scales.
                const Real mass = std::pow(Real{10}, Real{3} * rng.unit()) *
                                  (Real{1} + std::abs(rng.unit()));
                const Real scale = std::pow(Real{10}, Real{2} * rng.unit());
                Vec2 position{rng.unit() * scale, rng.unit() * scale};
                // Every fifth configuration shares coordinates or whole
                // positions between neighbours, where a sign of zero differs
                // between pos_i - pos_j and -(pos_j - pos_i).
                if (config % 5 == 4 && k > 0)
                {
                    position.x = bodies[k - 1].position.x;
                    if (k % 2 == 0)
                    {
                        position.y = bodies[k - 1].position.y;
                    }
                }
                bodies.push_back(Body2D{position, Vec2{rng.unit(), rng.unit()}, mass});
            }
            Real g = 1.0;
            Real softening = 0.0;
            if (config % 3 == 1)
            {
                softening = 0.05;
            }
            if (config % 8 == 7)
            {
                g = 1e-300; // couplings that underflow to zero for light bodies
            }
            if (config % 12 == 11)
            {
                g = 0.0;
            }
            MALLOY_CHECK_TRUE(compare_with_ordered_pairs(bodies, NBodySettings{g, softening}, 400));
        }

        // Coincident bodies with no softening, which contribute nothing.
        {
            std::vector<Body2D> bodies = {Body2D{Vec2{0.3, -0.2}, Vec2{}, 1.0},
                                          Body2D{Vec2{0.3, -0.2}, Vec2{0.1, 0.0}, 2.0},
                                          Body2D{Vec2{-1.0, 0.5}, Vec2{}, 0.5},
                                          Body2D{Vec2{0.3, -0.2}, Vec2{}, 3.0},
                                          Body2D{Vec2{2.0, 2.0}, Vec2{-0.3, 0.2}, 1.5}};
            MALLOY_CHECK_TRUE(compare_with_ordered_pairs(bodies, NBodySettings{1.0, 0.0}, 200));
        }
    }

    // --- Issue #72: the same binary repeats a 2D run bit for bit, and the
    //     total momentum the accelerations would change is zero up to
    //     rounding. The per-body sums are rounded, so the total is bounded by
    //     a small multiple of n * eps * sum |m_i a_i| rather than required to
    //     be exactly zero. ---
    {
        SplitMix64 rng{0x7200};
        std::vector<Body2D> bodies;
        for (int k = 0; k < 17; ++k)
        {
            const Real mass = Real{0.01} + Real{5} * std::abs(rng.unit());
            bodies.push_back(Body2D{Vec2{rng.unit(), rng.unit()}, Vec2{rng.unit(), rng.unit()}, mass});
        }
        const NBodySettings settings{1.0, 0.01};
        NBodyWorld a{SimulationSettings{0.001}, settings, bodies};
        NBodyWorld b{SimulationSettings{0.001}, settings, bodies};
        for (int step = 0; step < 500; ++step)
        {
            const std::vector<Vec2> acc = a.compute_accelerations();
            Real sum_x = 0.0;
            Real sum_y = 0.0;
            Real abs_x = 0.0;
            Real abs_y = 0.0;
            for (std::size_t k = 0; k < bodies.size(); ++k)
            {
                const Real mass = a.bodies()[k].mass;
                sum_x += mass * acc[k].x;
                sum_y += mass * acc[k].y;
                abs_x += std::abs(mass * acc[k].x);
                abs_y += std::abs(mass * acc[k].y);
            }
            const Real n = static_cast<Real>(bodies.size());
            const Real momentum_eps = std::numeric_limits<Real>::epsilon();
            MALLOY_CHECK_TRUE(std::abs(sum_x) <= Real{4} * n * momentum_eps * abs_x);
            MALLOY_CHECK_TRUE(std::abs(sum_y) <= Real{4} * n * momentum_eps * abs_y);

            MALLOY_CHECK_TRUE(a.step().ok());
            MALLOY_CHECK_TRUE(b.step().ok());
        }
        for (std::size_t k = 0; k < bodies.size(); ++k)
        {
            MALLOY_CHECK_TRUE(same_bits(a.bodies()[k].position, b.bodies()[k].position));
            MALLOY_CHECK_TRUE(same_bits(a.bodies()[k].velocity, b.bodies()[k].velocity));
        }
    }

    // --- M19: three dimensions. Every configuration below is deliberately NOT
    //     confined to a coordinate plane, because one that is would hide a
    //     dropped z entirely (docs/05, asymmetric configurations). ---
    {
        using malloy::math::Vec3;
        using malloy::nbody::Body3D;
        using malloy::nbody::NBody3DWorld;

        const Real inf3 = std::numeric_limits<Real>::infinity();
        const Real nan3 = std::numeric_limits<Real>::quiet_NaN();

        // Validation, including the squarable bound.
        MALLOY_CHECK_TRUE((Body3D{Vec3{1.0, 2.0, 3.0}, Vec3{}, 1.0}.is_valid()));
        MALLOY_CHECK_FALSE((Body3D{Vec3{}, Vec3{}, 0.0}.is_valid()));
        MALLOY_CHECK_FALSE((Body3D{Vec3{0.0, 0.0, nan3}, Vec3{}, 1.0}.is_valid()));
        MALLOY_CHECK_FALSE((Body3D{Vec3{}, Vec3{0.0, inf3, 0.0}, 1.0}.is_valid()));
        MALLOY_CHECK_FALSE((Body3D{Vec3{0.0, 0.0, 1.4e154}, Vec3{}, 1.0}.is_valid()));

        // --- The softening contract, the same number the 2D world pins,
        //     because it is the same denominator. r = 1, softening = 2, so
        //     r2 = 5 and |a| = 5^-1.5 = 0.0894427190999916. ---
        {
            std::vector<Body3D> b = {Body3D{Vec3{0.0, 0.0, 0.0}, Vec3{}, 1.0},
                                     Body3D{Vec3{0.0, 0.0, 1.0}, Vec3{}, 1.0}};
            NBody3DWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 2.0}, b};
            const auto acc = w.compute_accelerations();
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(
                acc[0], Vec3{0.0, 0.0, 0.0894427190999916}, 1e-15));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(
                acc[1], Vec3{0.0, 0.0, -0.0894427190999916}, 1e-15));
        }

        // --- Momentum and angular momentum are exact, and angular momentum is
        //     a VECTOR here. Every component of it is nonzero below, so a
        //     dropped one is not hidden by a zero. ---
        {
            const std::vector<Body3D> start = {
                Body3D{Vec3{1.0, -2.0, 0.5}, Vec3{0.1, 0.3, -0.2}, 1.5},
                Body3D{Vec3{-1.5, 0.75, -1.0}, Vec3{-0.2, 0.05, 0.4}, 2.5},
                Body3D{Vec3{0.25, 1.5, 2.0}, Vec3{0.15, -0.25, 0.1}, 0.75}};

            const Vec3 p0 = malloy::nbody::total_momentum(start);
            const Vec3 l0 = malloy::nbody::total_angular_momentum(start);

            // Not a planar configuration, and not a degenerate angular
            // momentum: if any of these were zero the conservation check below
            // would be weaker than it looks.
            MALLOY_CHECK_TRUE(std::abs(l0.x) > 0.1);
            MALLOY_CHECK_TRUE(std::abs(l0.y) > 0.1);
            MALLOY_CHECK_TRUE(std::abs(l0.z) > 0.1);

            NBody3DWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 0.05}, start};
            for (int i = 0; i < 5000; ++i)
            {
                MALLOY_CHECK_TRUE(w.step().ok());
            }

            // Both are exact for pairwise central forces, to all orders in dt:
            // the (i,j) and (j,i) torque contributions cancel identically. The
            // only error possible is rounding.
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(
                malloy::nbody::total_momentum(w.bodies()), p0, 1e-12));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(
                malloy::nbody::total_angular_momentum(w.bodies()), l0, 1e-12));
        }

        // --- The orbital plane is invariant, which is a statement three
        //     dimensions can make and two cannot. Angular momentum is exactly
        //     conserved, so its DIRECTION is fixed, so the orbit never leaves
        //     the plane it started in. The plane here is tilted away from every
        //     coordinate plane. ---
        {
            const Vec3 offset = malloy::math::normalize(Vec3{1.0, 1.0, 1.0});
            const Vec3 along = malloy::math::normalize(Vec3{1.0, -1.0, 0.0});

            std::vector<Body3D> b = {
                Body3D{Vec3{}, Vec3{}, 1.0},
                Body3D{offset, along * 1.0, 1e-6}};
            NBody3DWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 1e-6}, b};

            const Vec3 normal0 =
                malloy::math::normalize(malloy::nbody::total_angular_momentum(w.bodies()));
            MALLOY_CHECK_TRUE(std::abs(normal0.x) > 0.1);
            MALLOY_CHECK_TRUE(std::abs(normal0.z) > 0.1);

            for (int i = 0; i < 4000; ++i)
            {
                MALLOY_CHECK_TRUE(w.step().ok());
                // The orbiting body stays in the plane through the origin whose
                // normal is L: its position is always perpendicular to L.
                MALLOY_CHECK_NEAR(
                    malloy::math::dot(w.bodies()[1].position, normal0), 0.0, 1e-12);
            }
            const Vec3 normal1 =
                malloy::math::normalize(malloy::nbody::total_angular_momentum(w.bodies()));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(normal1, normal0, 1e-12));
        }

        // --- The 3D world reproduces the 2D one EXACTLY when the configuration
        //     lies in a plane. This is the strongest check available: it puts
        //     the new implementation against the one that has been tested since
        //     M4, rather than against a fresh derivation that could share a
        //     mistake with it. ---
        {
            const std::vector<Body2D> flat = {
                Body2D{Vec2{0.0, 0.0}, Vec2{0.0, 0.0}, 1.0},
                Body2D{Vec2{1.0, 0.0}, Vec2{0.0, 1.0}, 1e-6},
                Body2D{Vec2{-0.4, 0.9}, Vec2{0.3, -0.2}, 0.5}};
            std::vector<Body3D> lifted;
            for (const Body2D& body : flat)
            {
                lifted.push_back(Body3D{Vec3{body.position.x, body.position.y, 0.0},
                                        Vec3{body.velocity.x, body.velocity.y, 0.0},
                                        body.mass});
            }

            NBodyWorld two{SimulationSettings{0.001}, NBodySettings{1.0, 1e-3}, flat};
            NBody3DWorld three{SimulationSettings{0.001}, NBodySettings{1.0, 1e-3},
                               lifted};
            for (int i = 0; i < 3000; ++i)
            {
                MALLOY_CHECK_TRUE(two.step().ok());
                MALLOY_CHECK_TRUE(three.step().ok());
            }
            for (std::size_t i = 0; i < flat.size(); ++i)
            {
                // Bit for bit, not nearly: the two compute the same sums in the
                // same order, and the extra component contributes exact zeros.
                MALLOY_CHECK_NEAR(three.bodies()[i].position.x,
                                  two.bodies()[i].position.x, 0.0);
                MALLOY_CHECK_NEAR(three.bodies()[i].position.y,
                                  two.bodies()[i].position.y, 0.0);
                // And nothing drove the third component at all.
                MALLOY_CHECK_NEAR(three.bodies()[i].position.z, 0.0, 0.0);
                MALLOY_CHECK_NEAR(three.bodies()[i].velocity.z, 0.0, 0.0);
            }
        }

        // --- Coincident bodies with no softening stay finite rather than
        //     producing NaN, the same guard the 2D world has. ---
        {
            std::vector<Body3D> b = {Body3D{Vec3{}, Vec3{}, 1.0},
                                     Body3D{Vec3{}, Vec3{}, 1.0}};
            NBody3DWorld w{SimulationSettings{0.001}, NBodySettings{1.0, 0.0}, b};
            MALLOY_CHECK_TRUE(w.step().ok());
            MALLOY_CHECK_TRUE(malloy::math::is_finite(w.bodies()[0].position));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(w.bodies()[0].velocity,
                                                        Vec3{}, 0.0));
        }

        // --- Issue #49 in 3D: g == 0 contributes nothing at a separation of
        //     1e-110, where 1/r^3 is +inf, and real gravity there still fails
        //     the step and rolls back. The two move side by side, across the
        //     gap, so they are still that close where the pull is taken and the
        //     rollback has a half move to undo. ---
        {
            const Real gap = 1e-110;
            const std::vector<Body3D> b = {
                Body3D{Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, -0.5}, 1.0},
                Body3D{Vec3{gap, gap, 0.0}, Vec3{0.0, 0.0, -0.5}, 2.0}};

            NBody3DWorld off{SimulationSettings{0.01}, NBodySettings{0.0, 0.0}, b};
            const auto acc = off.compute_accelerations();
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(acc[0], Vec3{}, 0.0));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(acc[1], Vec3{}, 0.0));
            MALLOY_CHECK_TRUE(off.step().ok());
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(off.bodies()[0].velocity,
                                                        Vec3{0.0, 0.0, -0.5}, 0.0));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(off.bodies()[1].velocity,
                                                        Vec3{0.0, 0.0, -0.5}, 0.0));

            NBody3DWorld on{SimulationSettings{0.01}, NBodySettings{1.0, 0.0}, b};
            MALLOY_CHECK_TRUE(on.step().status == StepStatus::InvalidState);
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(on.bodies()[1].position,
                                                        Vec3{gap, gap, 0.0}, 0.0));
            MALLOY_CHECK_EQ(on.tick_count(), std::uint64_t{0});
        }

        // --- Issue #99 in 3D: the accessor reports the rolled-back pre-step
        //     bodies after a failed step that swapped buffers. ---
        {
            const std::vector<Body3D> before = {
                Body3D{Vec3{0.0, 0.0, 0.0}, Vec3{}, 1e300},
                Body3D{Vec3{1.0, 0.0, 0.0}, Vec3{}, 1e300}};
            NBody3DWorld w{SimulationSettings{1e10}, NBodySettings{1e10, 1.0}, before};
            MALLOY_CHECK_TRUE(w.validate() == StepStatus::Ok);

            const std::vector<Body3D>& live = w.bodies();
            const Body3D* cached = live.data();
            MALLOY_CHECK_TRUE(cached == w.bodies().data());

            MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidState);
            MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});
            MALLOY_CHECK_TRUE(&w.bodies() == &live);
            MALLOY_CHECK_EQ(w.bodies().size(), before.size());
            for (std::size_t i = 0; i < before.size(); ++i)
            {
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].position.x,
                                                before[i].position.x));
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].position.y,
                                                before[i].position.y));
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].position.z,
                                                before[i].position.z));
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].velocity.x,
                                                before[i].velocity.x));
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].velocity.y,
                                                before[i].velocity.y));
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].velocity.z,
                                                before[i].velocity.z));
                MALLOY_CHECK_TRUE(same_real_bits(w.bodies()[i].mass, before[i].mass));
            }
            (void)cached;
        }

        // --- Determinism, and a failing step leaving the state untouched. ---
        {
            const std::vector<Body3D> start = {
                Body3D{Vec3{0.4, -0.3, 0.7}, Vec3{0.0, 0.2, -0.1}, 2.0},
                Body3D{Vec3{-0.6, 0.5, -0.2}, Vec3{0.1, 0.0, 0.3}, 1.0}};
            NBody3DWorld a{SimulationSettings{0.001}, NBodySettings{1.0, 0.01}, start};
            NBody3DWorld b{SimulationSettings{0.001}, NBodySettings{1.0, 0.01}, start};
            for (int i = 0; i < 1000; ++i)
            {
                MALLOY_CHECK_TRUE(a.step().ok());
                MALLOY_CHECK_TRUE(b.step().ok());
            }
            for (std::size_t i = 0; i < start.size(); ++i)
            {
                MALLOY_CHECK_TRUE(malloy::math::approx_equal(
                    a.bodies()[i].position, b.bodies()[i].position, 0.0));
            }
            MALLOY_CHECK_EQ(a.tick_count(), std::uint64_t{1000});

            NBody3DWorld bad{SimulationSettings{-1.0}, NBodySettings{1.0, 0.0}, start};
            MALLOY_CHECK_TRUE(bad.validate() == StepStatus::InvalidSettings);
            MALLOY_CHECK_FALSE(bad.step().ok());
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(
                bad.bodies()[0].position, start[0].position, 0.0));
        }
    }

    // --- Changing a running world (ADR 0020). ---
    {
        using malloy::math::Vec3;
        using malloy::nbody::Body3D;
        using malloy::nbody::NBody3DWorld;

        const SimulationSettings sim{0.01};
        const NBodySettings gravity{1.0, 0.1};
        const auto stronger = [](NBodySettings& s) { s.g = 2.0; };
        const auto negative = [](NBodySettings& s) { s.softening = -1.0; };

        const auto flat = [&](const std::vector<Body2D>& bodies) {
            return NBodyWorld{sim, gravity, bodies};
        };
        const std::vector<Body2D> three = {Body2D{Vec2{0.0, 0.0}, Vec2{0.0, -0.1}, 3.0},
                                           Body2D{Vec2{1.0, 0.0}, Vec2{0.0, 1.5}, 0.2},
                                           Body2D{Vec2{-0.3, 2.0}, Vec2{-1.0, 0.0}, 0.1}};
        MALLOY_CHECK_EQ(world_changes::check_object_changes(
                            flat, three, Body2D{Vec2{3.0, 1.0}, Vec2{0.0, 0.9}, 0.5},
                            Body2D{Vec2{}, Vec2{}, 0.0}),
                        "");
        MALLOY_CHECK_EQ(world_changes::check_settings_change(
                            flat(three), &NBodyWorld::nbody_settings,
                            &NBodyWorld::set_nbody_settings, stronger, negative),
                        "");

        const auto space = [&](const std::vector<Body3D>& bodies) {
            return NBody3DWorld{sim, gravity, bodies};
        };
        const std::vector<Body3D> three3d = {
            Body3D{Vec3{0.0, 0.0, 0.0}, Vec3{0.0, -0.1, 0.0}, 3.0},
            Body3D{Vec3{1.0, 0.0, 0.2}, Vec3{0.0, 1.5, 0.1}, 0.2},
            Body3D{Vec3{-0.3, 2.0, -0.4}, Vec3{-1.0, 0.0, 0.3}, 0.1}};
        const Body3D moon{Vec3{3.0, 1.0, 0.5}, Vec3{0.0, 0.9, 0.0}, 0.5};
        MALLOY_CHECK_EQ(world_changes::check_object_changes(space, three3d, moon,
                                                            Body3D{Vec3{}, Vec3{}, 0.0}),
                        "");
        MALLOY_CHECK_EQ(world_changes::check_settings_change(
                            space(three3d), &NBody3DWorld::nbody_settings,
                            &NBody3DWorld::set_nbody_settings, stronger, negative),
                        "");

        // A moon brings its momentum, and the sum stays at the new value.
        NBody3DWorld world = space(three3d);
        for (int i = 0; i < 200; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        const Vec3 expected = total_momentum(world.bodies()) + moon.velocity * moon.mass;
        MALLOY_CHECK_TRUE(world.add(moon) == StepStatus::Ok);
        for (int i = 0; i < 1000; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_TRUE(malloy::math::approx_equal(total_momentum(world.bodies()), expected,
                                                     1e-12));
        MALLOY_CHECK_EQ(world.tick_count(), std::uint64_t{1200});

        // A world that starts out refused is mended by taking out the cause.
        std::vector<Body3D> broken = three3d;
        broken[1].mass = -1.0;
        NBody3DWorld mended = space(broken);
        MALLOY_CHECK_TRUE(mended.set_nbody_settings(gravity) == StepStatus::InvalidState);
        MALLOY_CHECK_TRUE(mended.add(moon) == StepStatus::Ok);
        MALLOY_CHECK_FALSE(mended.step().ok());
        MALLOY_CHECK_TRUE(mended.remove(1) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(mended.step().ok());
    }

    if (test_orbits() != 0)
    {
        return 1;
    }

    std::cout << "malloy_nbody_tests passed\n";
    return 0;
}
