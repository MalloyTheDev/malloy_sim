#include <malloy/ascii/grid.hpp>
#include <malloy/math/math.hpp>
#include <malloy/charges/charges.hpp>
#include <malloy/nbody/nbody.hpp>
#include <malloy/particles/particles.hpp>
#include <malloy/rigid/rigid.hpp>
#include <malloy/springs/springs.hpp>
#include <malloy/scenario/problems.hpp>
#include <malloy/scenario/rounding.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/sim_core/sim_core.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

// The terminal app (M5, M8): runs a scenario of any of the ten `type`s and
// reports that domain's diagnostics together with an ASCII view of the body
// positions (a 3D run is drawn as its projection onto the xy plane). The
// scenario is loaded from a file given as the single argument, or, with no
// argument, the built-in N-body scenarios run. The file can be a scene as well
// (ADR 0022), which has its changes made and its checks evaluated on the way.
// The app stays dumb: it owns no physics, no rendering math, and has no CLI
// parser (docs/03, rules 14-15).
//
// Since M41 it builds each world, reads each world's diagnostics and formats
// each report line through the run layer (malloy/scenario/run.hpp), which the
// 3D viewer shares, so nothing a second front end needs lives only here. What
// stays is the terminal's own part: the run headers, the ASCII view and its
// framing, and the loop that steps to the end.

using malloy::ascii::fit_viewport;
using malloy::ascii::render;
using malloy::ascii::Viewport;
using malloy::charges::Charge3DWorld;
using malloy::charges::ChargeWorld;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::nbody::Body2D;
using malloy::nbody::NBodySettings;
using malloy::nbody::NBodyWorld;
using malloy::particles::ParticleSettings;
using malloy::particles::ParticleSettings3D;
using malloy::particles::ParticleWorld;
using malloy::particles::ParticleWorld3D;
using malloy::rigid::RigidBody2D;
using malloy::rigid::RigidWorld;
using malloy::scenario::parse_scenario_file;
using malloy::scenario::ScenarioParseResult;
using malloy::scenario::ScenarioType;
using malloy::sim_core::SimulationSettings;
using malloy::sim_core::StepStatus;
using malloy::springs::SpringWorld;
using malloy::springs::SpringWorld3D;

namespace
{
// Size of the ASCII debug view. Roughly 2:1 because terminal cells are about
// twice as tall as they are wide, so a square region of world space reads as
// square on screen.
constexpr int view_width = 61;
constexpr int view_height = 25;

// The positions of any bodies that have one, as the plain point list the ASCII
// view works with.
//
// At M10 this was two copies and a comment saying the duplication was three
// lines and the abstraction would be a template or a base class, so the copies
// won. It is now three copies, which is the threshold this project uses as
// evidence rather than coincidence (ADR 0008). A template over "has a position"
// is not a base class and invents no vocabulary, so rule 12 is untouched.
//
// malloy_rigid keeps its own extractor below, because it emits two points per
// body rather than one and is genuinely a different function.
template <typename Body>
std::vector<Vec2> positions_of(const std::vector<Body>& bodies)
{
    std::vector<Vec2> points;
    points.reserve(bodies.size());
    for (const Body& body : bodies)
    {
        points.push_back(body.position);
    }
    return points;
}

// Draws the current body positions, first expanding `view` so that every body
// is inside it. The view only ever grows: refitting it from scratch each frame
// would rescale the picture every report and make a stationary body appear to
// drift, while growing keeps the framing steady and still guarantees no body is
// silently clipped. The extents are printed so a change of scale is visible.
void print_view(Viewport& view, const std::vector<Vec2>& points)
{
    const Viewport frame = fit_viewport(points);

    view.min_x = std::min(view.min_x, frame.min_x);
    view.max_x = std::max(view.max_x, frame.max_x);
    view.min_y = std::min(view.min_y, frame.min_y);
    view.max_y = std::max(view.max_y, frame.max_y);

    std::cout << render(points, view, view_width, view_height) << "  view x ["
              << view.min_x << ", " << view.max_x << "]  y [" << view.min_y << ", "
              << view.max_y << "]\n";
}

// Prints one report: the shared report line for the world's current state,
// then the ASCII view of it.
template <typename World, typename Points>
void print_report(std::int64_t step_index, const World& world, Viewport& view,
                  const Points& points_of)
{
    std::cout << malloy::scenario::report_line(step_index, malloy::scenario::readout(world))
              << '\n';
    print_view(view, points_of(world));
}

// Drives one world to completion, reporting every output_every steps. Returns 0
// on success, 1 on step failure.
//
// One copy rather than four. It is a template over the world type, not a base
// class: RigidWorld, ParticleWorld, NBodyWorld and SpringWorld share nothing but
// a step() returning StepResult, and giving them a common base is exactly what
// CLAUDE.md rule 12 forbids. Duck typing here costs nothing and invents no
// vocabulary.
//
// The int64 counter is the reason this is worth factoring at all. With
// steps == INT_MAX an int counter reaches INT_MAX, passes the loop test, and
// overflows on ++, which is undefined behaviour and in practice never
// terminates. That fix was replicated in all four runners but explained in only
// one, so three copies carried a correctness-critical detail with no note
// saying why it mattered.
template <typename World, typename Report>
int drive(const char* title, World& world, const Report& report, int steps,
          int output_every, malloy::scenario::Rounding& rounding)
{
    report(0);
    for (std::int64_t step = 1; step <= steps; ++step)
    {
        if (!world.step().ok())
        {
            std::cerr << title << ": step " << step << " failed\n";
            return 1;
        }
        rounding.add_step(world);
        if (output_every > 0 && step % output_every == 0)
        {
            report(step);
        }
    }
    return 0;
}

// Validates the world, then drives it to completion with the shared report line
// and this app's ASCII view. Returns 1 on an invalid configuration or a failed
// step.
template <typename World, typename Points>
int validate_and_drive(const char* title, World& world, const Points& points_of,
                       int steps, int output_every)
{
    if (world.validate() != StepStatus::Ok)
    {
        std::cerr << title << ": invalid configuration\n";
        return 1;
    }

    // One view for the whole run, seeded from the initial state and grown as
    // needed, so successive frames share a scale and can be compared.
    Viewport view = fit_viewport(points_of(world));

    const auto report = [&world, &view, &points_of](std::int64_t step_index) {
        print_report(step_index, world, view, points_of);
    };

    malloy::scenario::Rounding rounding(world);
    const int exit_code = drive(title, world, report, steps, output_every, rounding);

    // Says so when something is too far out to be calculated well (ADR 0029): on stderr,
    // after the run, and with the exit code it had, as for the fast pairs below.
    const std::string warning = malloy::scenario::rounding_warning(rounding, world);
    if (!warning.empty())
    {
        std::cerr << title << ": " << warning << '\n';
    }
    return exit_code;
}

// Says so when pairs moved so fast that they passed through each other without
// colliding (issue #90). On stderr and after the run, so the results on stdout
// stay what they were, and the exit code does not change: the run did what it was
// asked. A run that failed part way says it too.
template <typename World>
void warn_of_missed_pairs(const char* title, const World& world)
{
    const std::string warning = malloy::scenario::missed_pairs_warning(world.missed_pairs());
    if (!warning.empty())
    {
        std::cerr << title << ": " << warning << '\n';
    }
}

// The orthographic flattening of 3D positions onto the xy plane for the debug
// view: plot (x, y), drop z.
//
// An orthographic projection along z, and nothing cleverer. malloy_ascii plots
// points that are already in the view plane, and drawing a 3D scene properly is
// a different problem rather than a wider one (ADR 0009); the 3D viewer
// (malloy_viewer, M41) draws these worlds properly, and this flattening is only
// the terminal base's view.
//
// The consequence is worth knowing while reading a frame: motion along z is
// invisible here, so an orbit tilted out of the xy plane looks like an ellipse
// rather than a circle, two bodies at different depths can overlap, and a body
// tumbling in place does not move on screen at all (the view plots CENTRES; the
// rotation is in the diagnostics columns). A helical charge orbit reads as a
// circle from this angle.
//
// One template over "has a 3D position", for the five 3D body types, which
// share that field name and nothing else.
template <typename Body>
std::vector<Vec2> projected(const std::vector<Body>& bodies)
{
    std::vector<Vec2> points;
    points.reserve(bodies.size());
    for (const Body& body : bodies)
    {
        points.push_back(Vec2{body.position.x, body.position.y});
    }
    return points;
}

// The points the ASCII view shows for a rigid body: its centre of mass and its
// body origin. Both are real state rather than an invented marker, and when the
// two are offset the origin visibly orbits the centre, which is how rotation
// becomes legible in a character grid.
std::vector<Vec2> rigid_points(const std::vector<RigidBody2D>& bodies)
{
    std::vector<Vec2> points;
    points.reserve(bodies.size() * 2);
    for (const RigidBody2D& body : bodies)
    {
        points.push_back(malloy::rigid::center_of_mass(body));
        points.push_back(body.position);
    }
    return points;
}

// Runs one particle scenario to completion. Deliberately a separate function
// from run_scenario: ParticleWorld and NBodyWorld share no base class, and
// ADR 0006 says a dispatch switch is the whole mechanism.
int run_particles(const char* title, ParticleWorld world, int steps, int output_every)
{
    const ParticleSettings& settings = world.particle_settings();
    std::cout << "\n== " << title << " ==  particles=" << world.particles().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps
              << "  restitution=" << settings.restitution;
    if (malloy::scenario::has_thermal_wall(settings))
    {
        std::cout << "  seed=" << settings.seed; // a thermal run depends on it
    }
    std::cout << '\n';

    const auto points = [](const ParticleWorld& w) { return positions_of(w.particles()); };
    const int exit_code = validate_and_drive(title, world, points, steps, output_every);
    warn_of_missed_pairs(title, world);
    return exit_code;
}

// Runs one 3D colliding-particle scenario. A tenth concrete runner and the
// tenth branch of the dispatch switch: ADR 0006 once more, still no base class.
int run_particles3d(const char* title, ParticleWorld3D world, int steps,
                    int output_every)
{
    const ParticleSettings3D& settings = world.particle_settings();
    std::cout << "\n== " << title << " ==  particles=" << world.particles().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps
              << "  restitution=" << settings.restitution << "  (3D)";
    if (malloy::scenario::has_thermal_wall(settings))
    {
        std::cout << "  seed=" << settings.seed; // a thermal run depends on it
    }
    std::cout << '\n';

    const auto points = [](const ParticleWorld3D& w) { return projected(w.particles()); };
    const int exit_code = validate_and_drive(title, world, points, steps, output_every);
    warn_of_missed_pairs(title, world);
    return exit_code;
}

// Runs one rigid-body scenario. A third concrete runner: RigidWorld shares no
// base class with the other two, and the dispatch switch is the whole
// mechanism (ADR 0006).
int run_rigid(const char* title, RigidWorld world, int steps, int output_every)
{
    std::cout << "\n== " << title << " ==  bodies=" << world.bodies().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps << '\n';

    const auto points = [](const RigidWorld& w) { return rigid_points(w.bodies()); };
    const int exit_code = validate_and_drive(title, world, points, steps, output_every);
    warn_of_missed_pairs(title, world);
    return exit_code;
}

// Runs one 3D N-body scenario. A sixth concrete runner and a sixth branch of
// the dispatch switch, with no base class: ADR 0006 holds in three dimensions
// exactly as it does in two.
int run_nbody3d(const char* title, malloy::nbody::NBody3DWorld world, int steps,
                int output_every)
{
    std::cout << "\n== " << title << " ==  bodies=" << world.bodies().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps
              << "  (3D)" << '\n';

    const auto points = [](const malloy::nbody::NBody3DWorld& w) {
        return projected(w.bodies());
    };
    return validate_and_drive(title, world, points, steps, output_every);
}

// Runs one 3D rigid-body scenario. A seventh concrete runner and a seventh
// branch of the dispatch switch: ADR 0006 again, and still no base class.
int run_rigid3d(const char* title, malloy::rigid::Rigid3DWorld world, int steps,
                int output_every)
{
    std::cout << "\n\n== " << title << " ==  bodies=" << world.bodies().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps
              << "  (3D)" << '\n';

    const auto points = [](const malloy::rigid::Rigid3DWorld& w) {
        return projected(w.bodies());
    };
    const int exit_code = validate_and_drive(title, world, points, steps, output_every);
    warn_of_missed_pairs(title, world);
    return exit_code;
}

// Runs one charged-particle scenario. A fifth concrete runner, and the fifth
// branch of the dispatch switch: no base class, exactly as ADR 0006 intends.
int run_charges(const char* title, ChargeWorld world, int steps, int output_every)
{
    std::cout << "\n== " << title << " ==  charges=" << world.particles().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps << '\n';

    const auto points = [](const ChargeWorld& w) { return positions_of(w.particles()); };
    return validate_and_drive(title, world, points, steps, output_every);
}

// Runs one 3D charged-particle scenario. An eighth concrete runner and an
// eighth branch of the dispatch switch: ADR 0006 once more, still no base class.
int run_charges3d(const char* title, Charge3DWorld world, int steps, int output_every)
{
    std::cout << "\n== " << title << " ==  charges=" << world.particles().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps
              << "  (3D)" << '\n';

    const auto points = [](const Charge3DWorld& w) { return projected(w.particles()); };
    return validate_and_drive(title, world, points, steps, output_every);
}

// Runs one spring scenario. A fourth concrete runner: SpringWorld shares no
// base class with the other three (ADR 0006, ADR 0008).
int run_springs(const char* title, SpringWorld world, int steps, int output_every)
{
    std::cout << "\n== " << title << " ==  bodies=" << world.bodies().size()
              << "  springs=" << world.network().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps << '\n';

    const auto points = [](const SpringWorld& w) { return positions_of(w.bodies()); };
    return validate_and_drive(title, world, points, steps, output_every);
}

// Runs one 3D spring scenario. A ninth concrete runner and a ninth branch of
// the dispatch switch: ADR 0006 once more, still no base class.
int run_springs3d(const char* title, SpringWorld3D world, int steps, int output_every)
{
    std::cout << "\n== " << title << " ==  bodies=" << world.bodies().size()
              << "  springs=" << world.network().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps
              << "  (3D)" << '\n';

    const auto points = [](const SpringWorld3D& w) { return projected(w.bodies()); };
    return validate_and_drive(title, world, points, steps, output_every);
}

// Runs one N-body scenario to completion, printing system diagnostics every
// output_every steps. Returns 0 on success, 1 on validation/step failure.
int run_scenario(const char* title, NBodyWorld world, int steps, int output_every)
{
    std::cout << "\n== " << title << " ==  bodies=" << world.bodies().size()
              << "  dt=" << world.simulation_settings().dt << "  steps=" << steps << '\n';

    const auto points = [](const NBodyWorld& w) { return positions_of(w.bodies()); };
    return validate_and_drive(title, world, points, steps, output_every);
}

// The built-in scenarios, run when no scenario file is given.
int run_builtin_scenarios()
{
    const int rc = run_scenario(
        "two-body orbit (normalized units)",
        NBodyWorld{SimulationSettings{0.001}, NBodySettings{1.0, 0.000001},
                   {Body2D{Vec2{0.0, 0.0}, Vec2{0.0, 0.0}, 1.0},
                    Body2D{Vec2{1.0, 0.0}, Vec2{0.0, 1.0}, 0.000001}}},
        10000, 1000);
    if (rc != 0)
    {
        return rc;
    }

    const Real omega = 0.75984; // circular angular velocity for the unit triangle
    return run_scenario(
        "equilateral three-body (Lagrange)",
        NBodyWorld{SimulationSettings{0.001}, NBodySettings{1.0, 0.001},
                   {Body2D{Vec2{1.0, 0.0}, Vec2{0.0, omega}, 1.0},
                    Body2D{Vec2{-0.5, 0.8660254},
                           Vec2{-0.8660254 * omega, -0.5 * omega}, 1.0},
                    Body2D{Vec2{-0.5, -0.8660254},
                           Vec2{0.8660254 * omega, -0.5 * omega}, 1.0}}},
        10000, 1000);
}

// Runs a parsed scenario file. Returns 0 on success, 1 on a refused world or a
// failed step.
int run_file(const char* path, const malloy::scenario::Scenario& s)
{
    // The whole multi-domain mechanism: one switch, one concrete runner per
    // domain, no base class (ADR 0006). Each world is built by the run
    // layer's function for its type, the one the viewer calls too.
    namespace run = malloy::scenario;
    switch (s.type)
    {
    case ScenarioType::NBody:
        return run_scenario(path, run::make_nbody_world(s), s.steps,
                            s.output_every);
    case ScenarioType::Particles:
        return run_particles(path, run::make_particle_world(s), s.steps,
                             s.output_every);
    case ScenarioType::Rigid:
        return run_rigid(path, run::make_rigid_world(s), s.steps, s.output_every);
    case ScenarioType::Springs:
        return run_springs(path, run::make_spring_world(s), s.steps,
                           s.output_every);
    case ScenarioType::Charges:
        return run_charges(path, run::make_charge_world(s), s.steps,
                           s.output_every);
    case ScenarioType::NBody3D:
        return run_nbody3d(path, run::make_nbody3d_world(s), s.steps,
                           s.output_every);
    case ScenarioType::Rigid3D:
        return run_rigid3d(path, run::make_rigid3d_world(s), s.steps,
                           s.output_every);
    case ScenarioType::Charges3D:
        return run_charges3d(path, run::make_charge3d_world(s), s.steps,
                             s.output_every);
    case ScenarioType::Springs3D:
        return run_springs3d(path, run::make_spring3d_world(s), s.steps,
                             s.output_every);
    case ScenarioType::Particles3D:
        return run_particles3d(path, run::make_particle3d_world(s), s.steps,
                               s.output_every);
    case ScenarioType::Cars:
    case ScenarioType::Pipes:
        break; // no scenario file has them: they come in a scene
    }
    return 1;
}

// The world of a scene, whichever of the seven it is, handed to `f`.
template <typename F>
auto with_world(const malloy::scene::Worlds& worlds, const F& f)
{
    return worlds.nbody() != nullptr       ? f(*worlds.nbody())
           : worlds.particles() != nullptr ? f(*worlds.particles())
           : worlds.rigid() != nullptr     ? f(*worlds.rigid())
           : worlds.springs() != nullptr   ? f(*worlds.springs())
           : worlds.cars() != nullptr      ? f(*worlds.cars())
           : worlds.pipes() != nullptr     ? f(*worlds.pipes())
                                           : f(*worlds.charges());
}

std::vector<Vec2> scene_points(const malloy::scene::Worlds& worlds)
{
    return with_world(worlds, [&]([[maybe_unused]] const auto& world) {
        if constexpr (requires { world.vessels(); })
        {
            // From the side: where the picture has each, and as high as its water stands.
            const malloy::scenario::Scenario now = worlds.moment();
            std::vector<Vec2> points;
            for (std::size_t i = 0; i < now.vessels.size(); ++i)
            {
                points.push_back(Vec2{now.vessel_places[i].x, now.vessels[i].surface()});
            }
            return points;
        }
        else if constexpr (requires { world.particles(); })
        {
            return projected(world.particles());
        }
        else if constexpr (requires { world.cars(); })
        {
            // From the side: along the road and up, since nothing goes off it.
            std::vector<Vec2> points;
            for (const auto& car : world.cars())
            {
                const auto place = malloy::scenario::place_on_road(world.road(), car.position);
                points.push_back(Vec2{place.x, place.z});
            }
            return points;
        }
        else
        {
            return projected(world.bodies());
        }
    });
}

// Evaluates one check at the step it is for, says what came out, and returns whether it
// held.
bool print_check(const malloy::scene::Timeline& run, const malloy::scene::Check& check)
{
    const malloy::scene::CheckResult result = malloy::scene::check_now(run, check);
    std::cout << (result.ok ? "  check ok: " : "  check FAILED: ");
    if (check.id != malloy::scene::no_id)
    {
        std::cout << run.label(check.id) << ' ';
    }
    std::cout << check.quantity;
    if (result.value)
    {
        std::cout << ' ' << malloy::scenario::format_number(*result.value) << ", expected "
                  << malloy::scenario::format_number(check.value) << " within "
                  << malloy::scenario::format_number(check.tolerance) << '\n';
        return result.ok;
    }
    const char* before = " is not there at this step. There is: ";
    for (const std::string& name : malloy::scene::measurable(run, check.id))
    {
        std::cout << before << name;
        before = ", ";
    }
    std::cout << (before[0] == ',' ? "\n" : " is not there at this step\n");
    return false;
}

// Whether the rest of a run fits in the work that a file may ask for, which the parser of
// scenario files asks before the first step (issue #25). A change can make every step
// after it cost more, so here it is asked again after each of them.
class Budget
{
public:
    // `readings` is how often the whole run is still to be measured, for a report or a check,
    // which costs as much as a step.
    bool fits(const malloy::scene::Timeline& run, std::uint64_t steps, std::uint64_t readings)
    {
        constexpr double for_one_change = 4.0; // an object, copied a few times
        const malloy::scenario::Scenario now = run.worlds().moment();
        const std::size_t copied =
            malloy::scenario::entity_count(now) + now.road_settings.stretches.size();
        spent_ += static_cast<double>(run.tick() - since_) * each_;
        spent_ += static_cast<double>((run.done() - changes_) * copied) * for_one_change;
        since_ = run.tick();
        changes_ = run.done();
        each_ = malloy::scenario::step_work(now);
        return spent_ + static_cast<double>(steps - since_ + readings) * each_ <=
               malloy::scenario::max_run_work;
    }

    // Nobody can tell beforehand how hard a step of a network of pipes will be, so what each step
    // has cost is added up as the run goes.
    void count(const malloy::scene::Timeline& run)
    {
        const auto* const world = run.worlds().pipes();
        counted_ += world == nullptr ? 0.0 : static_cast<double>(world->last_work());
    }
    // What looks at it from here will cost. Each solves the next step, which can be far harder than
    // the last one was, and one for a thing that is not there solves it twice. So a copy takes it.
    void count_looks(const malloy::scene::Timeline& run, std::size_t looks)
    {
        if (run.worlds().pipes() != nullptr && looks > 0)
        {
            malloy::scene::Worlds next = run.worlds();
            next.step();
            counted_ += static_cast<double>(next.pipes()->last_work()) *
                        (2.0 * static_cast<double>(looks) + 1.0);
        }
    }
    bool used_up() const { return counted_ > malloy::scenario::max_run_work; }

private:
    double counted_{0.0};
    double spent_{0.0};
    double each_{0.0};
    std::uint64_t since_{0};
    std::size_t changes_{0};
};

// What a run has to say at its end beside its checks, on stderr.
void warn_of_run(const char* path, const malloy::scene::Timeline& run)
{
    const auto warn = [&](const std::string& text) {
        std::cerr << path << ": warning: " << text << '\n';
    };
    for (const malloy::scenario::Quantity& row : run.readouts())
    {
        if (row.label == "Missed collisions")
        {
            warn("fast objects passed through each other without colliding: " + row.text);
        }
    }
    const auto far = run.worlds().too_far_out();
    if (!far.empty())
    {
        warn(run.label(far.front().id) + ' ' + far.front().text + " First seen in step " +
             std::to_string(far.front().tick) + '.' +
             (far.size() == 1
                  ? std::string{}
                  : " The same goes for " + std::to_string(far.size() - 1) + " more."));
    }
    if (run.done() < run.changes().size())
    {
        warn("changes at steps that the run did not come to: " +
             std::to_string(run.changes().size() - run.done()));
    }
    if (const auto tick = run.differs())
    {
        warn("at step " + std::to_string(*tick) +
             " this is no longer the run that was saved. Another version or another computer "
             "can compute the last places differently.");
    }
}

// Runs a scene file (ADR 0022) for as many steps as its science asks for, with the
// changes it holds, and evaluates its checks. Returns 1 when the file is refused, asks for
// too much, or has a change that is not taken, and when a step or a check fails.
int run_scene(const char* path)
{
    using namespace malloy::scene;
    OpenedScene opened = open_scene_file(path);
    for (const std::string& error : opened.errors)
    {
        std::cerr << "scene error: " << error << '\n';
    }
    if (!opened.run)
    {
        return 1;
    }
    Timeline& run = *opened.run;
    const malloy::scenario::Scenario& science = run.start().science.settings;
    const auto steps = static_cast<std::uint64_t>(science.steps);
    const auto every = static_cast<std::uint64_t>(std::max(science.output_every, 0));
    std::vector<Check> checks = opened.file.checks;
    std::stable_sort(checks.begin(), checks.end(),
                     [](const Check& a, const Check& b) { return a.tick < b.tick; });
    if (!checks.empty() && checks.back().tick > steps)
    {
        std::cerr << "scene error: a check is at step " << checks.back().tick
                  << ", past the run's " << steps << '\n';
        return 1;
    }

    std::cout << "\n== " << path << " ==  objects=" << run.start().things.size()
              << "  changes=" << run.changes().size() << "  dt=" << science.simulation.dt
              << "  steps=" << steps << "  (scene)\n";
    const auto reports_left = [&](std::uint64_t tick) {
        return every > 0 ? steps / every - tick / every + 1 : 1;
    };
    const auto report = [](Viewport& frame, const Worlds& worlds) {
        std::cout << with_world(worlds,
                                [&](const auto& world) {
                                    return malloy::scenario::report_line(
                                        static_cast<std::int64_t>(worlds.tick_count()),
                                        malloy::scenario::readout(world));
                                })
                  << '\n';
        print_view(frame, scene_points(worlds));
    };
    Viewport view = fit_viewport(scene_points(run.worlds()));
    Budget budget;
    std::size_t told = 0;
    std::size_t not_taken = 0;
    std::size_t checked = 0;
    std::size_t failed = 0;
    bool stopped = false;
    while (true)
    {
        const bool changed = run.tick() == 0 || told < run.done();
        for (; told < run.done(); ++told)
        {
            const Problem* const refusal = run.refusal(told);
            not_taken += refusal == nullptr ? 0U : 1U;
            std::cout << "  step " << run.tick() << ": "
                      << (refusal == nullptr ? std::string{} : "NOT TAKEN: ")
                      << run.describe(run.changes()[told].change)
                      << (refusal == nullptr ? std::string{} : " (" + describe(*refusal) + ')')
                      << '\n';
        }
        budget.count(run);
        std::size_t due = checked; // they are in the order of their steps
        while (due < checks.size() && checks[due].tick == run.tick())
        {
            ++due;
        }
        budget.count_looks(run, due - checked);
        if (budget.used_up() ||
            (changed &&
             !budget.fits(run, steps, reports_left(run.tick()) + checks.size() - checked)))
        {
            std::cerr << path << ": from step " << run.tick()
                      << " on, the run asks for more work than a file may (fewer steps or "
                         "objects will do)\n";
            stopped = true;
            break;
        }
        if (run.tick() == 0 || (every > 0 && run.tick() % every == 0))
        {
            report(view, run.worlds());
        }
        for (; checked < checks.size() && checks[checked].tick == run.tick(); ++checked)
        {
            failed += print_check(run, checks[checked]) ? 0U : 1U;
        }
        if (run.tick() == steps)
        {
            break;
        }
        if (!run.step().ok())
        {
            std::cerr << path << ": step " << run.tick() + 1 << " failed";
            if (const auto stuck = run.worlds().stuck())
            {
                std::cerr << ": " << run.label(stuck->id) << ' ' << stuck->text;
            }
            std::cerr << '\n';
            stopped = true;
            break;
        }
    }
    warn_of_run(path, run);
    if (not_taken > 0)
    {
        std::cerr << path << ": " << not_taken << " of " << run.changes().size()
                  << " changes were not taken\n";
    }
    if (failed > 0)
    {
        std::cerr << path << ": " << failed << " of " << checks.size() << " checks failed\n";
    }
    return stopped || not_taken > 0 || failed > 0 ? 1 : 0;
}

// Says on stderr what the world refused in a file, one reason a line, each with
// the line of the file it is about (issue #71). Nothing for a file whose world
// is valid, which is one that failed in a step.
void explain_refusal(const ScenarioParseResult& parsed)
{
    constexpr std::size_t max_printed = 10;
    const std::vector<malloy::scenario::Problem> list =
        malloy::scenario::problems(parsed.scenario);
    for (std::size_t i = 0; i < std::min(list.size(), max_printed); ++i)
    {
        std::cerr << "  "
                  << malloy::scenario::describe(parsed.scenario.type, list[i], parsed.lines)
                  << '\n';
    }
    if (list.size() > max_printed)
    {
        std::cerr << "  and " << list.size() - max_printed << " more\n";
    }
}
} // namespace

int main(int argc, char** argv)
{
    std::cout << "MalloySim nbody_terminal\n";
    std::cout << std::fixed << std::setprecision(8);

    // With a path argument, load and run that scenario file; otherwise run the
    // built-in scenarios. A single positional path, with no flags and no CLI
    // parser.
    if (argc >= 2)
    {
        if (malloy::scene::is_scene_file(argv[1]))
        {
            return run_scene(argv[1]);
        }
        const ScenarioParseResult parsed = parse_scenario_file(argv[1]);
        if (!parsed.ok)
        {
            std::cerr << "scenario error: " << parsed.error << '\n';
            return 1;
        }
        // Refuse a file that defines nothing to simulate, rather than "run" an
        // empty default world and report success on a broken input (issue #31).
        if (malloy::scenario::entity_count(parsed.scenario) == 0)
        {
            std::cerr << "scenario error: the file defines nothing to simulate "
                         "(no bodies, particles, charges or springs)\n";
            return 1;
        }
        const int exit_code = run_file(argv[1], parsed.scenario);
        if (exit_code != 0)
        {
            explain_refusal(parsed);
        }
        return exit_code;
    }

    return run_builtin_scenarios();
}
