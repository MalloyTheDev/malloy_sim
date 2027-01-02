#include <malloy/scene/try_many.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iterator>
#include <span>
#include <string_view>
#include <utility>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/scene/ready.hpp>

namespace malloy::scene
{
namespace
{
using math::Vec3;
using What = Vary::What;

constexpr Real pi = 3.14159265358979323846;
constexpr Keep few{2, 0}; // nobody takes these runs back

bool is_number(std::string_view setting)
{
    return setting != "steps" && setting != "output_every";
}
bool of_the_start(const Vary& vary)
{
    return vary.what == What::Setting && (vary.name == "dt" || vary.name == "seed");
}

// A name in `names` is "hx" of "hx hy hz".
std::string name_of_part(std::string_view names, std::size_t part)
{
    for (; part > 0; --part)
    {
        names.remove_prefix(std::min(names.find(' ') + 1, names.size()));
    }
    return std::string{names.substr(0, names.find(' '))};
}

std::string without_unit(std::string label)
{
    const std::size_t at = label.find(" (radians)");
    return at == std::string::npos ? label : label.erase(at);
}

// Nothing for what has no velocity of its own in space. A car has a speed along its road.
std::optional<Vec3> velocity_of(const Worlds& worlds, Id id)
{
    const std::optional<scenario::Object> object = worlds.object(id);
    const std::span<const Real> v =
        object ? scenario::values_of(*object, "vx") : std::span<const Real>{};
    return v.size() == 3 ? std::optional{Vec3{v[0], v[1], v[2]}} : std::nullopt;
}

// Against gravity, which a gas can have as well as solid bodies.
Vec3 up_of(const Worlds& worlds)
{
    const auto* const gas = worlds.particles();
    const Vec3 up = gas == nullptr ? Vec3{} : math::normalize(-gas->particle_settings().gravity);
    return math::length(up) > Real{0} ? up : up_in(worlds);
}

// Which way is up, and which way a body goes over the ground. One that goes straight up goes
// along x, or along y where up is x.
struct Level
{
    Vec3 up;
    Vec3 along;
};
Level level_of(const Worlds& worlds, const Vec3& velocity)
{
    const Vec3 up = up_of(worlds);
    const Real speed = math::length(velocity);
    const auto flat = [&](const Vec3& v) { return v - up * math::dot(v, up); };
    Vec3 along = flat(velocity);
    if (!(math::length(along) > Real{1e-9} * speed))
    {
        along = flat(std::abs(up.x) < Real{0.9} ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    }
    return {up, math::normalize(along)};
}

// A turn as somebody typed it last: at the start, with an Add or with a Set. A world keeps
// another form, which has no axis while there is no turn.
struct Turn
{
    Vec3 axis{};
    Real angle{0.0}; // in radians
};
std::optional<Turn> read_turn(std::span<const Real> axis, std::span<const Real> angle)
{
    return axis.size() == 3 && angle.size() == 1
               ? std::optional{Turn{{axis[0], axis[1], axis[2]}, angle[0]}}
               : std::nullopt;
}
std::optional<Turn> turn_of(const scenario::Object& object)
{
    return read_turn(scenario::values_of(object, "axisx"), scenario::values_of(object, "angle"));
}
std::optional<Turn> typed_turn(const Scene& start, std::span<const TimedChange> made, Id id)
{
    const Thing* const thing = find(start, id);
    std::optional<Turn> out = thing == nullptr ? std::nullopt : turn_of(thing->object);
    for (const TimedChange& timed : made)
    {
        const Add* const add = std::get_if<Add>(&timed.change);
        const Set* const set = std::get_if<Set>(&timed.change);
        if (add != nullptr && add->thing.id == id)
        {
            out = turn_of(add->thing.object);
        }
        else if (set != nullptr && set->id == id && set->field == "turn" &&
                 set->values.size() == 4)
        {
            const std::span<const Real> values{set->values};
            out = read_turn(values.first(3), values.last(1));
        }
    }
    return out;
}

// The typed one where the body still stands like that, so that 30 degrees are about the axis that
// somebody gave it. Otherwise the one that it has come to.
std::optional<Turn> turn_now(const scenario::Object& object, const std::optional<Turn>& typed)
{
    const std::optional<Turn> now = turn_of(object);
    if (!now || !typed || !(math::length(typed->axis) > Real{0}))
    {
        return now;
    }
    const math::Quat a = math::from_axis_angle(now->axis, now->angle);
    const math::Quat b = math::from_axis_angle(typed->axis, typed->angle);
    const auto near = [&](Real sign)
    {
        return std::abs(a.w - sign * b.w) < Real{1e-12} &&
               math::length(a.v - b.v * sign) < Real{1e-12};
    };
    return near(1) || near(-1) ? typed : now;
}

const scenario::Setting* find_setting(const std::vector<scenario::Setting>& all,
                                      const std::string& name)
{
    const auto at = std::find_if(all.begin(), all.end(), [&](const scenario::Setting& s)
                                 { return s.name == name && is_number(s.name); });
    return at == all.end() ? nullptr : &*at;
}

Real number_in(const scenario::Setting& setting, std::size_t part)
{
    const std::string& text = setting.values[part].text;
    Real out = 0;
    std::from_chars(text.data(), text.data() + text.size(), out); // in every locale
    return out;
}

std::vector<Problem> refusal(Id id, std::string who, std::string reason, std::string field = {})
{
    return {Problem{id, std::move(who), std::move(field), std::move(reason)}};
}

// The change that sets the number in a run as it is now, or why there is none. Whether the
// value is a good one is for the run to say.
std::vector<Problem> set_to(const Worlds& worlds, const Names& names,
                            const std::optional<Turn>& typed, const Vary& vary, Real value,
                            std::vector<Change>& out)
{
    const auto refuse = [&](std::string reason)
    { return refusal(vary.id, worlds.label(vary.id, names), std::move(reason), vary.name); };
    if (vary.what == What::Setting)
    {
        const std::vector<scenario::Setting> all = scenario::settings(worlds.moment());
        const scenario::Setting* const setting = find_setting(all, vary.name);
        if (vary.id != worlds.science() || setting == nullptr ||
            vary.part >= setting->values.size())
        {
            return refuse("has no such setting to try");
        }
        SetSetting change{vary.id, vary.name, {}};
        for (std::size_t i = 0; i < setting->values.size(); ++i)
        {
            change.values.push_back(i == vary.part ? value : number_in(*setting, i));
        }
        out.emplace_back(std::move(change));
        return {};
    }
    const std::optional<scenario::Object> object = worlds.object(vary.id);
    if (!object)
    {
        return refuse("is not there");
    }
    if (vary.what == What::Field)
    {
        const std::optional<std::size_t> field = scenario::field_of(object->kind, vary.name);
        const std::span<const Real> values = scenario::values_of(*object, vary.name);
        if (!field || vary.part >= values.size() ||
            scenario::fields(object->kind)[*field].index || vary.name == "axisx")
        {
            return refuse("has no such number to try");
        }
        const std::optional<Turn> turn =
            vary.name == "angle" ? turn_now(*object, typed) : std::nullopt;
        if (turn)
        {
            const Vec3& axis = turn->axis;
            out.emplace_back(Set{vary.id, "turn", {axis.x, axis.y, axis.z, value * pi / 180}});
            return {};
        }
        Set change{vary.id, vary.name, {values.begin(), values.end()}};
        change.values[vary.part] = value;
        out.emplace_back(std::move(change));
        return {};
    }
    const std::optional<Vec3> now = velocity_of(worlds, vary.id);
    const Real speed = now ? math::length(*now) : Real{0};
    if (!(speed > Real{0}))
    {
        return refuse("does not move, so it has no throw to change");
    }
    if (vary.what == What::ThrowSpeed && value < Real{0})
    {
        return refuse("needs a throw speed of 0 or more");
    }
    Vec3 next = *now / speed * value;
    if (vary.what == What::ThrowAngle)
    {
        const Level level = level_of(worlds, *now);
        const Real angle = value * pi / 180;
        next = (level.along * std::cos(angle) + level.up * std::sin(angle)) * speed;
    }
    out.emplace_back(Set{vary.id, "vx", {next.x, next.y, next.z}});
    return {};
}

// A change of the run itself that was refused is left out, as a Timeline leaves it out.
std::string not_taken(std::uint64_t tick, const Problem& problem)
{
    return "a change at step " + std::to_string(tick) + " was not taken: " + describe(problem);
}
void take_own(Worlds& worlds, const TimedChange& own, std::string& warning)
{
    const std::vector<Problem> refused = worlds.apply(own.change);
    if (!refused.empty() && warning.empty())
    {
        warning = not_taken(own.tick, refused.front());
    }
}

std::string said(const std::vector<Problem>& problems)
{
    return problems.empty() ? "cannot be run" : describe(problems.front());
}
} // namespace

std::optional<Varied> varied(const Timeline& run, const Vary& vary)
{
    std::vector<Varied> all = can_vary(run, vary.id);
    const auto at = std::find_if(all.begin(), all.end(),
                                 [&](const Varied& v)
                                 {
                                     const bool thrown = vary.what == What::ThrowAngle ||
                                                         vary.what == What::ThrowSpeed;
                                     return thrown ? v.vary.what == vary.what : v.vary == vary;
                                 });
    return at == all.end() ? std::nullopt : std::optional{std::move(*at)};
}

std::vector<Varied> can_vary(const Timeline& run, Id id)
{
    const Worlds& worlds = run.worlds();
    std::vector<Varied> out;
    if (id == worlds.science())
    {
        const scenario::Scenario now = worlds.moment();
        const auto& walls = now.particle3d_settings.wall_temperature;
        const bool draws = std::max({walls.min_x, walls.max_x, walls.min_y, walls.max_y,
                                     walls.min_z, walls.max_z}) > Real{0};
        for (const scenario::Setting& setting : scenario::settings(now))
        {
            if (!is_number(setting.name) || (setting.name == "seed" && !draws))
            {
                continue;
            }
            for (std::size_t i = 0; i < setting.values.size(); ++i)
            {
                const std::string axis = setting.values[i].axis;
                out.push_back({Vary{What::Setting, id, setting.name, i},
                               axis.empty() ? setting.label : setting.label + ' ' + axis,
                               setting.dimension,
                               {},
                               number_in(setting, i)});
            }
        }
        return out;
    }
    const std::optional<scenario::Object> object = worlds.object(id);
    if (!object)
    {
        return out;
    }
    const std::optional<Turn> turn = turn_now(
        *object, typed_turn(run.start(), std::span{run.changes()}.first(run.done()), id));
    for (const scenario::Field& field : scenario::fields(object->kind))
    {
        const std::string name = name_of_part(field.names, 0);
        if (field.index || name == "axisx")
        {
            continue;
        }
        const std::span<const Real> values = scenario::values_of(*object, name);
        for (std::size_t i = 0; i < values.size(); ++i)
        {
            const char axis = name_of_part(field.names, i).back();
            const bool angle = name == "angle" && turn;
            out.push_back(
                {Vary{What::Field, id, name, i},
                 without_unit(field.label) +
                     (values.size() == 1 ? std::string{}
                                         : std::string{' ', static_cast<char>(axis - 'a' + 'A')}),
                 field.dimension, angle ? "degrees" : "",
                 angle ? scenario::degrees_of(turn->angle) : values[i]});
        }
    }
    if (const std::optional<Vec3> v = velocity_of(worlds, id); v && math::length(*v) > Real{0})
    {
        const Level level = level_of(worlds, *v);
        const Real angle = std::atan2(math::dot(*v, level.up), math::dot(*v, level.along));
        out.push_back({Vary{What::ThrowAngle, id, {}, 0},
                       "Throw angle",
                       {},
                       "degrees",
                       scenario::degrees_of(angle)});
        out.push_back({Vary{What::ThrowSpeed, id, {}, 0},
                       "Throw speed",
                       scenario::dimension::velocity,
                       {},
                       math::length(*v)});
    }
    return out;
}

std::vector<Real> evenly(Real first, Real last, std::size_t count)
{
    std::vector<Real> out;
    if (!std::isfinite(first) || !std::isfinite(last) || count > max_tries)
    {
        return out;
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        const Real part =
            count == 1 ? Real{0} : static_cast<Real>(i) / static_cast<Real>(count - 1);
        out.push_back(i > 0 && i + 1 == count ? last : first * (1 - part) + last * part);
    }
    return out;
}

std::vector<Real> by_factors(Real first, Real last, std::size_t count)
{
    std::vector<Real> out;
    const bool one_side = (first > 0 && last > 0) || (first < 0 && last < 0);
    if (!one_side || !std::isfinite(first) || !std::isfinite(last) || count > max_tries)
    {
        return out;
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        const Real part =
            count == 1 ? Real{0} : static_cast<Real>(i) / static_cast<Real>(count - 1);
        // In logarithms, where no quotient of two numbers far apart can overflow.
        const Real size =
            std::exp(std::log(std::abs(first)) * (1 - part) + std::log(std::abs(last)) * part);
        out.push_back(i == 0 ? first : i + 1 == count ? last : std::copysign(size, first));
    }
    return out;
}

// --- The runs ---

ManyRuns::ManyRuns(Record record, Plan plan, Timeline base)
    : record_{std::move(record)}, plan_{std::move(plan)}, base_{std::move(base)}
{
    for (const Wanted& wanted : plan_.wanted)
    {
        asked_.push_back(wanted.reading);
        every_step_ = every_step_ || wanted.when != Wanted::When::AtTheEnd;
    }
    if (plan_.ending)
    {
        asked_.push_back(plan_.ending->reading);
        every_step_ = true;
    }
    most_ = plan_.from;
    for (std::size_t i = 0; i < plan_.values.size(); ++i)
    {
        tried_.push_back({});
        tried_.back().value = plan_.values[i];
        most_ += std::min(steps_of(i), max_all_steps + 1); // so that no sum can overflow
    }
}

ManyRuns::Begun ManyRuns::begin(Record record, Plan plan)
{
    Begun out;
    const auto refuse = [&](std::string reason, Id id = no_id, std::string who = {})
    { out.problems.push_back(Problem{id, std::move(who), {}, std::move(reason)}); };
    const Vary* const vary = std::get_if<Vary>(&plan.what);
    if (plan.values.empty() || plan.values.size() > max_tries)
    {
        refuse("there can be 1 to " + std::to_string(max_tries) + " runs, and this is " +
               std::to_string(plan.values.size()));
    }
    if (vary == nullptr &&
        std::get<std::vector<std::vector<Change>>>(plan.what).size() != plan.values.size())
    {
        refuse("there are not as many changes as values");
    }
    if (plan.wanted.empty() || plan.wanted.size() > max_wanted)
    {
        refuse("there can be 1 to " + std::to_string(max_wanted) +
               " results of a run, and this is " + std::to_string(plan.wanted.size()));
    }
    if (plan.steps == 0 || plan.steps > max_all_steps || plan.from > max_all_steps)
    {
        refuse("a run needs 1 step or more, and " + std::to_string(max_all_steps) +
               " are the most there can be");
    }
    if (plan.ending && !std::isfinite(plan.ending->value))
    {
        refuse("the value at which a run ends has to be a number");
    }
    Timeline::Begun begun = Timeline::begin(record, few);
    if (!begun.run)
    {
        out.problems.insert(out.problems.end(), begun.problems.begin(), begun.problems.end());
    }
    if (!out.problems.empty())
    {
        return out;
    }

    const bool late = !record.changes.empty() && record.changes.back().tick > 0;
    if (vary != nullptr && of_the_start(*vary))
    {
        if (plan.from > 0)
        {
            refuse("the timestep and the seed belong to the start, and can be tried from there "
                   "only");
        }
        else if (late && vary->name == "dt")
        {
            refuse(
                "another timestep would move the changes that are made on the way, which stand "
                "at numbers of steps");
        }
    }
    // What is there at the start can be looked at now, and what comes later is told by the runs.
    if (vary != nullptr && plan.from == 0 && out.problems.empty())
    {
        std::vector<Change> change;
        out.problems =
            set_to(begun.run->worlds(), begun.run->names(), std::nullopt, *vary, Real{0}, change);
    }
    if (!out.problems.empty())
    {
        return out;
    }
    ManyRuns runs{std::move(record), std::move(plan), std::move(*begun.run)};
    if (runs.most_ > max_all_steps)
    {
        refuse("that is " + std::to_string(runs.most_) + " steps, and " +
               std::to_string(max_all_steps) + " are the most there can be");
        return out;
    }
    out.runs = std::move(runs);
    return out;
}

bool ManyRuns::varies_start() const
{
    const Vary* const vary = std::get_if<Vary>(&plan_.what);
    return vary != nullptr && of_the_start(*vary);
}

// Of another timestep as many as come nearest to the same time.
std::uint64_t ManyRuns::steps_of(std::size_t index) const
{
    const Vary* const vary = std::get_if<Vary>(&plan_.what);
    if (vary == nullptr || !varies_start() || vary->name != "dt")
    {
        return plan_.steps;
    }
    const Real dt = plan_.values[index];
    if (!(dt > Real{0})) // the run says so itself, and takes none
    {
        return 1;
    }
    const Real steps = std::round(static_cast<Real>(plan_.steps) *
                                  (record_.start.science.settings.simulation.dt / dt));
    return steps > static_cast<Real>(max_all_steps)
               ? max_all_steps + 1
               : std::max<std::uint64_t>(static_cast<std::uint64_t>(steps), 1);
}

std::vector<Problem> ManyRuns::start_with(Real value, Scene& start) const
{
    scenario::Scenario& settings = start.science.settings;
    if (std::get<Vary>(plan_.what).name == "dt")
    {
        settings.simulation.dt = value;
    }
    else
    {
        if (!(value >= Real{0} && value <= static_cast<Real>(max_id) &&
              value == std::floor(value)))
        {
            return refusal(start.science.id, {},
                           "Seed must be a whole number from 0 to " + std::to_string(max_id),
                           "seed");
        }
        settings.particle3d_settings.seed = static_cast<std::uint64_t>(value);
    }
    return problems(start);
}

std::vector<Problem> ManyRuns::changes_of(std::size_t index, const Worlds& at,
                                          std::vector<Change>& out) const
{
    if (const Vary* const vary = std::get_if<Vary>(&plan_.what))
    {
        const auto later =
            std::find_if(record_.changes.begin(), record_.changes.end(),
                         [&](const TimedChange& c) { return c.tick > plan_.from; });
        return set_to(at, base_.names(),
                      typed_turn(record_.start, {record_.changes.begin(), later}, vary->id),
                      *vary, plan_.values[index], out);
    }
    out = std::get<std::vector<std::vector<Change>>>(plan_.what)[index];
    return {};
}

ManyRuns::Numbers ManyRuns::read(const Running& run) const
{
    Numbers out(asked_.size());
    for (std::size_t i = 0; i < asked_.size(); ++i)
    {
        if (asked_[i].id == no_id && asked_[i].quantity == time_reading)
        {
            out[i] = run.worlds.elapsed_time() - run.began;
            continue;
        }
        // All of one object at once, where the first of them stands.
        const auto same = [&](const Reading& r) { return r.id == asked_[i].id; };
        if (std::find_if(asked_.begin(), asked_.end(), same) - asked_.begin() !=
            static_cast<std::ptrdiff_t>(i))
        {
            continue;
        }
        std::vector<std::string> names;
        std::vector<std::size_t> places;
        for (std::size_t j = i; j < asked_.size(); ++j)
        {
            if (same(asked_[j]))
            {
                names.push_back(asked_[j].quantity);
                places.push_back(j);
            }
        }
        const Numbers found = measure(run.worlds, base_.names(), asked_[i].id, names);
        for (std::size_t j = 0; j < places.size(); ++j)
        {
            out[places[j]] = found[j];
        }
    }
    return out;
}

void ManyRuns::close()
{
    done_ += running_ ? running_->left : 0;
    running_.reset();
    ++current_;
}

void ManyRuns::fail(std::string problem)
{
    Tried& out = tried_[current_];
    out.state = Tried::State::Failed;
    out.problem = std::move(problem);
    close();
}

void ManyRuns::begin_run()
{
    const std::uint64_t steps = steps_of(current_);
    std::optional<Worlds> worlds;
    std::vector<Change> changes;
    std::vector<Problem> found;
    if (varies_start())
    {
        Scene start = record_.start;
        found = start_with(plan_.values[current_], start);
        worlds = found.empty() ? Worlds::make(start) : std::nullopt;
    }
    else
    {
        worlds = base_.worlds();
        found = changes_of(current_, *worlds, changes);
    }
    const std::vector<TimedChange>& own = record_.changes;
    std::size_t next = 0;
    std::string warning;
    if (const std::optional<Timeline::Refused> refused = base_.refused();
        refused && !varies_start())
    {
        warning = not_taken(record_.changes[refused->change].tick, refused->problem);
    }
    if (worlds)
    {
        for (; next < own.size() && own[next].tick <= plan_.from; ++next)
        {
            if (varies_start())
            {
                take_own(*worlds, own[next], warning);
            }
        }
        found = found.empty() ? make_changes(*worlds, changes) : found;
        // What a run takes can still be nothing that a record may hold, such as a number given
        // twice. Each run is one that can be opened.
        if (found.empty() && std::holds_alternative<std::vector<std::vector<Change>>>(plan_.what))
        {
            found = record_of(current_).problems;
        }
    }
    if (!worlds || !found.empty())
    {
        done_ += steps;
        fail(said(found));
        return;
    }
    running_ = Running{std::move(*worlds), steps, 1, next, 0.0, {}, {}, {}, {}};
    running_->every = std::max<std::uint64_t>((steps + max_path - 3) / (max_path - 2), 1);
    running_->began = running_->worlds.elapsed_time();
    tried_[current_].warning = std::move(warning);
    if (every_step_)
    {
        running_->before = read(*running_);
        running_->largest = running_->before;
        running_->smallest = running_->before;
    }
    if (const std::optional<Motion> there = motion_of(running_->worlds, plan_.follow))
    {
        running_->place = there->position;
        tried_[current_].path.push_back(there->position);
    }
}

// All of them, or why not, with the names that no world knows.
std::vector<Problem> ManyRuns::make_changes(Worlds& worlds,
                                            const std::vector<Change>& changes) const
{
    for (const Change& change : changes)
    {
        std::vector<Problem> found = worlds.apply(change);
        for (Problem& problem : found)
        {
            problem.who = problem.id == no_id || problem.who.empty() ? problem.who
                                                                     : base_.label(problem.id);
        }
        if (!found.empty())
        {
            return found;
        }
    }
    return {};
}

bool ManyRuns::came_to_end(const Numbers& before, const Numbers& now, Real& part) const
{
    if (!plan_.ending || !now.back() || !before.back())
    {
        return false;
    }
    const Real from = *before.back();
    const Real to = *now.back();
    const Real value = plan_.ending->value;
    if (plan_.ending->rising ? !(from < value && to >= value) : !(from > value && to <= value))
    {
        return false;
    }
    part = (value - from) / (to - from);
    return true;
}

void ManyRuns::note(const Numbers& now)
{
    for (std::size_t i = 0; i < now.size(); ++i)
    {
        std::optional<Real>& most = running_->largest[i];
        std::optional<Real>& least = running_->smallest[i];
        if (now[i])
        {
            most = most ? std::max(*most, *now[i]) : *now[i];
            least = least ? std::min(*least, *now[i]) : *now[i];
        }
    }
}

void ManyRuns::finish(const Numbers& end)
{
    Tried& out = tried_[current_];
    std::vector<Real> results;
    for (std::size_t i = 0; i < plan_.wanted.size(); ++i)
    {
        const Wanted::When when = plan_.wanted[i].when;
        const std::optional<Real> value = when == Wanted::When::AtTheEnd  ? end[i]
                                          : when == Wanted::When::Largest ? running_->largest[i]
                                                                          : running_->smallest[i];
        if (!value)
        {
            const Id id = asked_[i].id;
            fail((id == no_id ? std::string{"the run"} : base_.label(id)) + " gives no " +
                 asked_[i].quantity +
                 (when == Wanted::When::AtTheEnd ? " at the end" : " at any step"));
            return;
        }
        results.push_back(*value);
    }
    out.results = std::move(results);
    out.state = Tried::State::Done;
    close();
}

void ManyRuns::warn_of_far()
{
    Tried& out = tried_[current_];
    if (const std::vector<Worlds::TooFarOut> far = running_->worlds.too_far_out();
        !far.empty() && out.warning.empty())
    {
        out.warning = base_.label(far.front().id) + ' ' + far.front().text;
    }
}

void ManyRuns::step_run()
{
    Running& run = *running_;
    Tried& out = tried_[current_];
    if (!run.worlds.step().ok())
    {
        const std::optional<Worlds::Stuck> stuck = run.worlds.stuck();
        fail("step " + std::to_string(run.worlds.tick_count() + 1) + " failed" +
             (stuck ? ": " + base_.label(stuck->id) + ' ' + stuck->text : std::string{}));
        return;
    }
    ++out.steps;
    ++done_;
    --run.left;
    const Real time = run.worlds.elapsed_time() - run.began;
    const Real before = out.time;
    out.time = time;
    const bool last = run.left == 0;
    const std::vector<TimedChange>& own = record_.changes;
    const bool due = run.next < own.size() && own[run.next].tick == run.worlds.tick_count();

    // What a change does at once is no part of the way between two steps. So the run is looked at
    // before the changes of this step and after them.
    Numbers now = every_step_ || (last && !due) ? read(run) : Numbers{};
    Real part = 1;
    bool ended = came_to_end(run.before, now, part);
    if (due && !ended)
    {
        warn_of_far();
        for (; run.next < own.size() && own[run.next].tick == run.worlds.tick_count(); ++run.next)
        {
            take_own(run.worlds, own[run.next], out.warning);
        }
        const Numbers arrived = std::move(now);
        now = every_step_ || last ? read(run) : Numbers{};
        ended = came_to_end(arrived, now, part);
        part = 1;
    }
    const auto between = [&](Real from, Real to)
    { return part < Real{1} ? from + part * (to - from) : to; };
    for (std::size_t i = 0; i < now.size() && part < Real{1}; ++i)
    {
        now[i] = now[i] && run.before[i] ? std::optional{between(*run.before[i], *now[i])}
                                         : std::nullopt;
    }
    if (every_step_)
    {
        note(now);
        run.before = now;
    }
    if (const std::optional<Motion> there =
            plan_.follow == no_id ? std::nullopt : motion_of(run.worlds, plan_.follow))
    {
        const Vec3 was = run.place.value_or(there->position);
        run.place = there->position;
        if (ended || last || out.steps % run.every == 0)
        {
            out.path.push_back({between(was.x, there->position.x),
                                between(was.y, there->position.y),
                                between(was.z, there->position.z)});
        }
    }
    if (!ended && !last)
    {
        return;
    }
    warn_of_far();
    if (plan_.ending && !ended)
    {
        const Reading& reading = plan_.ending->reading;
        const std::string who =
            reading.id == no_id ? std::string{"the run"} : base_.label(reading.id);
        fail(!run.largest.back() ? who + " gives no " + reading.quantity + " at any step"
             : !now.back()
                 ? who + " gives no " + reading.quantity + " any more"
                 : who + ": " + reading.quantity + " did not " +
                       (plan_.ending->rising ? "rise" : "fall") + " to " +
                       scenario::format_number(plan_.ending->value) + " in " +
                       std::to_string(out.steps) + (out.steps == 1 ? " step" : " steps"));
        return;
    }
    out.time = between(before, time);
    finish(now);
}

bool ManyRuns::go_on(std::uint64_t steps)
{
    while (current_ < tried_.size())
    {
        if (comes_to_the_start())
        {
            if (steps == 0)
            {
                return true;
            }
            if (!base_.step().ok())
            {
                const std::string problem = "the run fails at step " +
                                            std::to_string(base_.tick() + 1) +
                                            ", before the number is set";
                done_ = most_;
                while (current_ < tried_.size())
                {
                    fail(problem);
                }
                return false;
            }
            ++done_;
        }
        else if (!running_)
        {
            begin_run();
            continue;
        }
        else if (steps == 0)
        {
            return true;
        }
        else
        {
            step_run();
        }
        --steps;
    }
    return false;
}

std::optional<std::uint64_t> ManyRuns::set_again() const
{
    const Vary* const vary = std::get_if<Vary>(&plan_.what);
    for (const TimedChange& timed : record_.changes)
    {
        if (vary == nullptr || timed.tick <= plan_.from)
        {
            continue;
        }
        const Set* const set = std::get_if<Set>(&timed.change);
        const SetSetting* const setting = std::get_if<SetSetting>(&timed.change);
        if ((vary->what == What::Field && set != nullptr && set->id == vary->id &&
             (set->field == vary->name || (set->field == "turn" && vary->name == "angle"))) ||
            (vary->what == What::Setting && setting != nullptr && setting->science == vary->id &&
             setting->name == vary->name))
        {
            return timed.tick;
        }
    }
    return std::nullopt;
}

ManyRuns::Opened ManyRuns::record_of(std::size_t index) const
{
    Opened out;
    if (index >= plan_.values.size())
    {
        out.problems = refusal(no_id, {}, "there is no such run");
        return out;
    }
    out.record = record_;
    if (varies_start())
    {
        out.problems = start_with(plan_.values[index], out.record.start);
        return out;
    }
    // Where the base has not come to the start yet, it goes there in a copy.
    Timeline at = base_;
    if (at.go_to(plan_.from) != sim_core::StepStatus::Ok)
    {
        out.problems = refusal(no_id, {}, "the run fails before the number is set");
        return out;
    }
    std::vector<Change> changes;
    out.problems = changes_of(index, at.worlds(), changes);
    if (out.problems.empty())
    {
        Worlds sample = at.worlds();
        out.problems = make_changes(sample, changes);
    }
    if (!out.problems.empty())
    {
        return out;
    }
    std::vector<TimedChange>& all = out.record.changes;
    auto later = std::find_if(all.begin(), all.end(),
                              [&](const TimedChange& c) { return c.tick > plan_.from; });
    // A group of its own, so that undo takes back what was tried and nothing else.
    const std::uint64_t group = (later == all.begin() ? 0 : std::prev(later)->group) + 1;
    std::for_each(later, all.end(), [](TimedChange& c) { ++c.group; });
    std::vector<TimedChange> timed;
    for (const Change& change : changes)
    {
        timed.push_back({plan_.from, group, change});
        out.record.start.last_id = std::max(out.record.start.last_id, subject(change));
    }
    all.insert(later, timed.begin(), timed.end());
    out.problems = Timeline::begin(out.record, few).problems;
    return out;
}
} // namespace malloy::scene
