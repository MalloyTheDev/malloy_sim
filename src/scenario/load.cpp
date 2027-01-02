#include <malloy/scenario/load.hpp>

#include <utility>

#include <malloy/scenario/problems.hpp>
#include <malloy/scenario/run.hpp>

namespace malloy::scenario
{
const char* type_name(ScenarioType type)
{
    switch (type)
    {
    case ScenarioType::NBody:
        return "nbody";
    case ScenarioType::Particles:
        return "particles";
    case ScenarioType::Rigid:
        return "rigid";
    case ScenarioType::Springs:
        return "springs";
    case ScenarioType::Charges:
        return "charges";
    case ScenarioType::NBody3D:
        return "nbody3d";
    case ScenarioType::Rigid3D:
        return "rigid3d";
    case ScenarioType::Charges3D:
        return "charges3d";
    case ScenarioType::Springs3D:
        return "springs3d";
    case ScenarioType::Particles3D:
        return "particles3d";
    case ScenarioType::Cars:
        return "cars";
    case ScenarioType::Pipes:
        return "pipes";
    }
    return "unknown";
}

bool is_3d(ScenarioType type)
{
    switch (type)
    {
    case ScenarioType::NBody3D:
    case ScenarioType::Rigid3D:
    case ScenarioType::Charges3D:
    case ScenarioType::Springs3D:
    case ScenarioType::Particles3D:
        return true;
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
    case ScenarioType::Cars:
    case ScenarioType::Pipes:
        return false;
    }
    return false;
}

bool fits_a_scene(ScenarioType type)
{
    return is_3d(type) || type == ScenarioType::Cars || type == ScenarioType::Pipes;
}

Domain domain_of(ScenarioType type)
{
    switch (type)
    {
    case ScenarioType::NBody:
    case ScenarioType::NBody3D:
        return Domain::Gravity;
    case ScenarioType::Particles:
    case ScenarioType::Particles3D:
        return Domain::Particles;
    case ScenarioType::Rigid:
    case ScenarioType::Rigid3D:
        return Domain::Rigid;
    case ScenarioType::Springs:
    case ScenarioType::Springs3D:
        return Domain::Springs;
    case ScenarioType::Charges:
    case ScenarioType::Charges3D:
        return Domain::Charges;
    case ScenarioType::Cars:
        return Domain::Cars;
    case ScenarioType::Pipes:
        return Domain::Pipes;
    }
    return Domain::Gravity;
}

const char* domain_name(Domain domain)
{
    switch (domain)
    {
    case Domain::Gravity:
        return "Gravity";
    case Domain::Particles:
        return "Particles";
    case Domain::Rigid:
        return "Rigid bodies";
    case Domain::Springs:
        return "Springs";
    case Domain::Charges:
        return "Charges";
    case Domain::Cars:
        return "Cars on a road";
    case Domain::Pipes:
        return "Tanks and pipes";
    }
    return "Unknown";
}

sim_core::StepStatus validate(const Scenario& s)
{
    switch (s.type)
    {
    case ScenarioType::NBody:
        return make_nbody_world(s).validate();
    case ScenarioType::Particles:
        return make_particle_world(s).validate();
    case ScenarioType::Rigid:
        return make_rigid_world(s).validate();
    case ScenarioType::Springs:
        return make_spring_world(s).validate();
    case ScenarioType::Charges:
        return make_charge_world(s).validate();
    case ScenarioType::NBody3D:
        return make_nbody3d_world(s).validate();
    case ScenarioType::Rigid3D:
        return make_rigid3d_world(s).validate();
    case ScenarioType::Charges3D:
        return make_charge3d_world(s).validate();
    case ScenarioType::Springs3D:
        return make_spring3d_world(s).validate();
    case ScenarioType::Particles3D:
        return make_particle3d_world(s).validate();
    case ScenarioType::Cars:
        return make_car_world(s).validate();
    case ScenarioType::Pipes:
        return make_pipe_world(s).validate();
    }
    return sim_core::StepStatus::InvalidSettings;
}

const char* status_text(sim_core::StepStatus status)
{
    switch (status)
    {
    case sim_core::StepStatus::Ok:
        return "ok";
    case sim_core::StepStatus::InvalidSettings:
        return "invalid settings";
    case sim_core::StepStatus::InvalidState:
        return "invalid state";
    }
    return "unknown status";
}

LoadResult load_scenario_file(const std::string& path)
{
    ScenarioParseResult parsed = parse_scenario_file(path);
    if (!parsed.ok)
    {
        return LoadResult{LoadStatus::ParseError, std::move(parsed.error), {}, {}, {}};
    }
    const ScenarioType type = parsed.scenario.type;
    // Before the world is asked: an empty file parses as an nbody scenario
    // with no bodies, which is a valid world.
    if (entity_count(parsed.scenario) == 0)
    {
        return LoadResult{LoadStatus::Empty,
                          "the file defines nothing to simulate "
                          "(no bodies, particles, charges or springs)",
                          {},
                          type,
                          {}};
    }
    const sim_core::StepStatus status = validate(parsed.scenario);
    if (status != sim_core::StepStatus::Ok)
    {
        std::vector<std::string> reasons;
        for (const Problem& problem : problems(parsed.scenario))
        {
            reasons.push_back(describe(type, problem, parsed.lines));
        }
        std::string error = "invalid configuration: " + reasons.front();
        if (reasons.size() > 1)
        {
            error += " (and " + std::to_string(reasons.size() - 1) + " more)";
        }
        return LoadResult{status == sim_core::StepStatus::InvalidState
                              ? LoadStatus::InvalidState
                              : LoadStatus::InvalidSettings,
                          std::move(error),
                          std::move(reasons),
                          type,
                          {}};
    }
    return LoadResult{LoadStatus::Ok, {}, {}, type, std::move(parsed.scenario)};
}
} // namespace malloy::scenario
