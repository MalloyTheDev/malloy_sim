#pragma once

#include <string>
#include <vector>

#include <malloy/scenario/scenario.hpp>
#include <malloy/sim_core/sim_core.hpp>

// Loading a scenario for a front end that stays open (issue #81): everything
// between a path and a run that is known to start, with nothing touched until
// it is. A front end keeps its current run while load_scenario_file() works on
// a candidate, and replaces the run only when the result is ok(), so a file
// that fails to load costs the user nothing.
//
// Like the rest of the run layer these are plain functions with a switch over
// ScenarioType inside (ADR 0006); no world outlives the call.
namespace malloy::scenario
{
// The spelling of a type in a scenario file: "nbody", "rigid3d", ... Cars and pipes have
// none there, and are "cars" and "pipes" in a scene file.
const char* type_name(ScenarioType type);

// Whether the type runs in three dimensions, the types the viewer draws.
bool is_3d(ScenarioType type);

// Whether a scene can hold the type (ADR 0022): the 3D ones, cars on a road and
// water in pipes, which are neither 2D nor 3D.
bool fits_a_scene(ScenarioType type);

// The physics domains. Each has a 2D and a 3D type, but for cars and pipes. In the order
// a list of scenarios is grouped in (docs/11, section 4).
enum class Domain
{
    Gravity,
    Particles,
    Rigid,
    Springs,
    Charges,
    Cars,
    Pipes,
};
Domain domain_of(ScenarioType type);
const char* domain_name(Domain domain); // "Gravity", "Rigid bodies", ...

// Builds the world the scenario declares, asks it to validate() and drops it.
sim_core::StepStatus validate(const Scenario& scenario);

// Why a file could not be loaded, in the order the checks are made.
enum class LoadStatus
{
    Ok,
    ParseError,      // unreadable, or refused by the parser
    Empty,           // parsed, but defines nothing to simulate (issue #31)
    InvalidSettings, // the world refused its settings
    InvalidState,    // the world refused its bodies
};

struct LoadResult
{
    LoadStatus status{LoadStatus::ParseError};
    // Empty when ok(). For a parse error, the parser's message as it gave it,
    // line number included. For a file its world refuses, "invalid configuration: "
    // and the first of the reasons below, with how many more there are. The path
    // is not repeated except by the parser's own open error.
    std::string error;
    // Why the world refused the file, one for each problem (problems.hpp, which
    // stops at 100), with the line of the object it is about: "line 12: Body 2:
    // mass must be above 0" (issue #71). Empty for every other status.
    std::vector<std::string> reasons{};
    // What the file says it is, for a front end that refuses a whole dimension
    // before it looks at why a file is invalid. Meaningless after ParseError.
    ScenarioType type{ScenarioType::NBody};
    Scenario scenario; // meaningful only when ok()

    bool ok() const { return status == LoadStatus::Ok; }
};

// Parses the file, refuses an empty scenario and validates the world it
// declares, so a caller that gets ok() can build that world and step it. Both
// dimensions load; a front end that draws only one asks is_3d().
LoadResult load_scenario_file(const std::string& path);

// The text of a world's refusal: "invalid settings" or "invalid state".
// validate() and step() report a category and nothing finer. problems() says
// which value of which object it was (issue #71).
const char* status_text(sim_core::StepStatus status);
} // namespace malloy::scenario
