#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>

// The settings of a whole 3D scenario as text a person can read and change
// (issue #81, docs/11 section 4): the timestep, the run length, and the uniform
// settings of its own type. Bodies, springs and ground planes are not settings;
// they are edited in the file. Nothing here writes a file.
namespace malloy::scenario
{
enum class SettingKind
{
    Real,  // a decimal number
    Count, // a whole number that fits an int
    Seed,  // a whole number of 64 bits
};

struct SettingValue
{
    const char* axis{""}; // "X", "min_x", or "" for a setting with one value
    std::string text;     // in full, so it reads back as the same value
};

struct Setting
{
    std::string label;
    Dimension dimension{};
    SettingKind kind{SettingKind::Real};
    std::string rule; // what it must be, after "must be": "from 0 to 1"
    std::string note; // what it does, for a tooltip; may be empty
    std::vector<SettingValue> values;
    std::string name; // as a Problem names it (problems.hpp): "dt", "restitution"
};

// The settings of a scenario in the order of docs/11 section 7.3. Empty for a
// type that does not fit a scene.
std::vector<Setting> settings(const Scenario& scenario);

// Why one setting was refused.
struct SettingError
{
    std::size_t setting{0}; // its place in the list that was handed in
    std::string message;
};

struct SettingsResult
{
    std::vector<SettingError> errors; // of single settings, in their order
    std::string error;                // of all of them together: a limit, or the world's refusal
    Scenario scenario;                // meaningful only when ok()

    bool ok() const { return errors.empty() && error.empty(); }
};

// `base` with the texts of `wanted`, a changed copy of settings(base), in place
// of its settings. Text is read by the parser's rules (a decimal number, with an
// optional sign and exponent; no hexadecimal), the result must be inside the
// limits a file has to meet (limit_error), and the world it declares must
// validate, so a caller that gets ok() can build that world and step it. `base`
// must have loaded, and is not changed.
SettingsResult with_settings(const Scenario& base, std::span<const Setting> wanted);

// What differs between the settings in use and those of the file, one line a
// setting, or empty when nothing does: "Restitution: 0.5 (file: 1)". The two
// must be the same file's scenario.
std::string changed_settings(const Scenario& used, const Scenario& file);

// What it takes to reach this state again, for the clipboard: the file, its
// type, the fixed timestep, the steps, the seed and the tick, and every setting
// that is not the file's.
std::string run_details(const Scenario& used, const Scenario& file,
                        const std::string& file_name, std::uint64_t tick);
} // namespace malloy::scenario
