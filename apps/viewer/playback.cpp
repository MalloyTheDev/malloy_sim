#include "playback.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/view3d/road.hpp>
#include <malloy/view3d/water.hpp>

namespace viewer
{
namespace run_layer = malloy::scenario;
namespace scene = malloy::scene;
namespace view3d = malloy::view3d;
using malloy::sim_core::StepStatus;

view3d::Frame build_frame(const scene::Worlds& worlds, const view3d::Bounds& bounds)
{
    return with_world(worlds, [&](const auto& world) {
        if constexpr (requires { world.vessels(); })
        {
            // Where they are on the ground is for the picture, and the scene has it.
            std::vector<malloy::math::Vec2> places;
            for (const scene::Id id : worlds.ids(run_layer::EntityKind::Body))
            {
                const std::optional<scene::Motion> there = scene::motion_of(worlds, id);
                places.push_back(there ? malloy::math::Vec2{there->position.x, there->position.y}
                                       : malloy::math::Vec2{});
            }
            return view3d::build_frame(world, places, bounds);
        }
        else
        {
            return view3d::build_frame(world, bounds);
        }
    });
}

const char* state_text(RunState state)
{
    switch (state)
    {
    case RunState::Ready:
        return "Ready";
    case RunState::Running:
        return "Running";
    case RunState::Paused:
        return "Paused";
    case RunState::Going:
        return "Going there";
    case RunState::Finished:
        return "At the end";
    case RunState::Failed:
        return "Failed";
    }
    return "Unknown";
}

std::string sentence(std::string reason)
{
    if (!reason.empty() && reason[0] >= 'a' && reason[0] <= 'z')
    {
        reason[0] = static_cast<char>(reason[0] - 'a' + 'A');
    }
    return reason;
}

double usual_speed(double dt, run_layer::Units units)
{
    constexpr double minute = 60.0;
    constexpr double hour = 60.0 * minute;
    constexpr double day = 24.0 * hour;
    double speed = 1.0;
    if (units == run_layer::Units::SI)
    {
        for (const double one : {10.0, minute, 10.0 * minute, hour, 6.0 * hour, day, 10.0 * day,
                                 100.0 * day, 1000.0 * day})
        {
            speed = one <= 60.0 * dt ? one : speed;
        }
    }
    return speed;
}

Playback::Begun Playback::begin(const Start& start, std::optional<std::uint64_t> stop_at,
                                double now)
{
    Begun begun = started(start.file.record,
                          std::make_shared<const run_layer::Scenario>(start.scenario), stop_at, now);
    if (begun.run)
    {
        begun.run->scene_.expect(start.file.prints);
        begun.run->mark_saved();
    }
    return begun;
}

Playback::Begun Playback::begin(const run_layer::Scenario& scenario,
                                std::optional<std::uint64_t> stop_at, double now)
{
    return begin(start_of(scenario), stop_at, now);
}

void Playback::mark_saved()
{
    scene_.mark_saved();
    unsaved_ = false;
    saved_edits_ = edits();
    saved_scenario_ = scenario_;
    saved_changes_ = scene_.changes();
    saved_recipes_ = scene_.start().recipes;
    settled_ = scene_.differs();
}

Playback::Begun Playback::again(const run_layer::Scenario& scenario,
                                std::optional<std::uint64_t> stop_at, double now) const
{
    scene::Record record = scene_.record();
    record.start.science.settings =
        scene::open_draft(run_layer::make_draft(scenario)).science.settings;
    for (scene::TimedChange& change : record.changes)
    {
        change.tick = same_moment(change.tick, scenario);
    }
    Begun begun = started(std::move(record),
                          std::make_shared<const run_layer::Scenario>(scenario), stop_at, now);
    if (begun.run)
    {
        begun.run->version_ = version_ + 1;
        begun.run->copies_ = copies_;
        begun.run->kept_ = kept_;
        begun.run->keep_saved(*this);
    }
    return begun;
}

// It may also be what was saved once more, when the settings were put back.
void Playback::keep_saved(const Playback& before)
{
    saved_scenario_ = before.saved_scenario_;
    saved_changes_ = before.saved_changes_;
    saved_edits_ = before.saved_edits_;
    saved_recipes_ = before.saved_recipes_;
    unsaved_ = scene_.changes() != saved_changes_ || scene_.start().recipes != saved_recipes_ ||
               !run_layer::changed_settings(*scenario_, *saved_scenario_).empty();
}

std::uint64_t Playback::same_moment(std::uint64_t tick, const run_layer::Scenario& scenario) const
{
    const double longer = dt() / scenario.simulation.dt;
    return longer == 1.0 ? tick
                         : static_cast<std::uint64_t>(std::llround(
                               std::min(static_cast<double>(tick) * longer, 1e15)));
}

Playback::Begun Playback::started(scene::Record record, From scenario,
                                  std::optional<std::uint64_t> limit, double now)
{
    scene::Timeline::Begun begun = scene::Timeline::begin(std::move(record));
    if (!begun.run)
    {
        Begun refused;
        for (const scene::Problem& problem : begun.problems)
        {
            refused.problem += (refused.problem.empty() ? "" : "\n") + scene::describe(problem);
        }
        return refused;
    }
    Begun ready;
    ready.run = Playback{std::move(*begun.run), std::move(scenario), limit, now};
    return ready;
}

namespace
{
std::uint64_t length_of(const run_layer::Scenario& scenario)
{
    return static_cast<std::uint64_t>(std::max(scenario.steps, 0));
}
} // namespace

Playback::Playback(scene::Timeline scene, From scenario, std::optional<std::uint64_t> limit,
                   double now)
    : scene_{std::move(scene)},
      scenario_{std::move(scenario)},
      limit_{limit},
      stop_{std::min(length_of(*scenario_), limit.value_or(length_of(*scenario_)))},
      usual_speed_{usual_speed(scene_.worlds().dt(), scene_.start().units)},
      // In seconds of the usual speed, since it takes speeds from 1/64 to 64.
      pacer_{scene_.worlds().dt() / usual_speed_,
             frame_cap(std::ldexp(usual_speed_, max_speed_exponent))},
      behind_until_{now},
      history_{length_of(*scenario_)}
{
    pacer_.set_paused(true, now, 0);
    sample(true);
}

// At most a quarter of a second of waiting at `speed` in one frame, so a stall (a
// dragged window, a breakpoint) is not repaid in a burst.
std::uint64_t Playback::frame_cap(double speed) const
{
    const double cap = std::floor(0.25 * speed / dt());
    if (!std::isfinite(cap) || cap < 1.0)
    {
        return 1;
    }
    return cap > 1e15 ? static_cast<std::uint64_t>(1e15) : static_cast<std::uint64_t>(cap);
}

RunState Playback::state() const
{
    if (failure_ != StepStatus::Ok)
    {
        return RunState::Failed;
    }
    if (target_)
    {
        return RunState::Going;
    }
    if (!pacer_.paused())
    {
        return RunState::Running;
    }
    if (stop_ && tick() == *stop_)
    {
        return RunState::Finished;
    }
    return tick() == 0 ? RunState::Ready : RunState::Paused;
}

bool Playback::can_step() const
{
    const RunState now = state();
    return now == RunState::Ready || now == RunState::Paused || now == RunState::Finished;
}

bool Playback::moving() const
{
    const RunState now = state();
    return now == RunState::Running || now == RunState::Going;
}

malloy::math::Real Playback::time_at(std::uint64_t tick) const
{
    return static_cast<malloy::math::Real>(tick) * dt(); // as every world counts it
}

void Playback::play(double now)
{
    if (!can_step())
    {
        return;
    }
    if (stop_ && tick() >= *stop_)
    {
        stop_.reset(); // whoever plays from the end wants to see more
    }
    pacer_.set_paused(false, now, tick());
}

void Playback::pause(double now)
{
    stay();
    if (!pacer_.paused())
    {
        pacer_.set_paused(true, now, tick());
    }
}

// Goes no further on the way to a moment, and forgets that the run was going there.
void Playback::stay()
{
    if (target_)
    {
        target_.reset();
        scene_.go_near(tick());
    }
}

bool Playback::step(double now)
{
    if (!can_step())
    {
        return false;
    }
    if (stop_ && tick() >= *stop_)
    {
        stop_.reset();
    }
    const bool taken = step_once(true);
    pacer_.rebase(now, tick());
    return taken;
}

void Playback::go_to(std::uint64_t tick, double now)
{
    if (!target_)
    {
        play_on_ = state() == RunState::Running;
    }
    pacer_.set_paused(true, now, this->tick());
    const bool back = tick < this->tick();
    const std::size_t done = scene_.done();
    scene_.go_near(std::min(tick, this->tick()));
    if (back)
    {
        version_ += scene_.done() != done ? 1 : 0;
        trails_.forget_after(this->tick());
        readouts_.reset();
        failure_ = StepStatus::Ok;
    }
    remember();
    if (failure_ == StepStatus::Ok) // otherwise the step that leads on is the one that failed
    {
        head_for(tick, now);
    }
}

// The scene stands at or before this step, and takes the steps that are left.
void Playback::head_for(std::uint64_t tick, double now)
{
    target_ = tick;
    arrive(now);
}

// --- changing ---

namespace
{
bool acts(const scene::Change& change)
{
    return !std::holds_alternative<scene::SetName>(change);
}

std::size_t count_acts(const std::vector<scene::TimedChange>& all, std::size_t from,
                       std::size_t to)
{
    return static_cast<std::size_t>(
        std::count_if(all.begin() + static_cast<std::ptrdiff_t>(from),
                      all.begin() + static_cast<std::ptrdiff_t>(to),
                      [](const scene::TimedChange& c) { return acts(c.change); }));
}
} // namespace

// How many changes have been made by this step that are more than a name. Only what is new
// since the last count is counted: a list can be long.
std::size_t Playback::touches() const
{
    const std::size_t done = scene_.done();
    if (done >= counted_)
    {
        touches_ += count_acts(scene_.changes(), counted_, done);
    }
    else
    {
        touches_ -= count_acts(scene_.changes(), done, counted_);
    }
    counted_ = done;
    return touches_;
}

const Playback::Since* Playback::since() const
{
    const auto found = since_.find(touches());
    return found == since_.end() ? nullptr : &found->second;
}

// Keeps this moment, when it is the first after a change, or an earlier one than is kept: the
// run may have been taken up again in between. What was kept of the oldest ones
// goes when there are many, or few large ones.
void Playback::remember()
{
    const std::size_t count = touches();
    if (const auto there = since_.find(count); there != since_.end())
    {
        if (there->second.tick <= tick())
        {
            return;
        }
        since_.erase(there);
    }
    since_.emplace(count, Since{tick(), worlds(), readouts(), scene::SpeedRecord{worlds()}});
    constexpr std::size_t most = 16;
    constexpr std::size_t most_things = 200000; // in all of them, at some 200 bytes each
    std::size_t things = worlds().count(run_layer::EntityKind::Body) +
                         worlds().count(run_layer::EntityKind::Spring);
    while (since_.size() > 2 && (since_.size() > most || since_.size() * things > most_things))
    {
        since_.erase(since_.begin()->first == count ? std::next(since_.begin()) : since_.begin());
    }
}

std::vector<scene::Answer> Playback::answers() const
{
    const Since* const from = since();
    return from == nullptr ? std::vector<scene::Answer>{}
                           : scene::known_answers({from->worlds, from->readouts},
                                                  {worlds(), readouts()});
}

std::uint64_t Playback::left_alone_since() const
{
    const Since* const from = since();
    return from == nullptr ? tick() : from->tick;
}

std::optional<scene::SpeedRecord::Spread> Playback::speeds() const
{
    const Since* const from = since();
    return from == nullptr ? std::nullopt : from->speeds.at(tick());
}

std::vector<scene::Problem> Playback::change(std::vector<scene::Change> group,
                                             const std::string& field)
{
    const bool acted = std::any_of(group.begin(), group.end(), acts);
    return changed(acted, [&](scene::Timeline& run) { return run.change(std::move(group), field); });
}

std::vector<scene::Problem> Playback::change_by(
    const std::function<std::vector<scene::Problem>(scene::Timeline&)>& make)
{
    return changed(true, make);
}

std::vector<scene::Problem> Playback::changed(
    bool acted, const std::function<std::vector<scene::Problem>(scene::Timeline&)>& make)
{
    const std::optional<std::uint64_t> on_the_way = target_;
    stay();
    std::optional<Copy> before;
    if (scene_.done() < scene_.changes().size())
    {
        before = copy();
    }
    std::vector<scene::Problem> problems = make(scene_);
    if (problems.empty())
    {
        if (before && scene_.done() == scene_.changes().size())
        {
            keep(std::move(*before));
        }
        counted_ = touches_ = 0;
        std::size_t kept = touches();
        if (acted) // all but those of the last group, which are there for the first time
        {
            const auto& all = scene_.changes();
            for (auto c = all.rbegin(); c != all.rend() && c->group == all.back().group; ++c)
            {
                kept -= acts(c->change) ? 1 : 0;
            }
        }
        has_changed(kept);
    }
    else if (on_the_way)
    {
        target_ = on_the_way;
        scene_.head_for(*on_the_way);
    }
    return problems;
}

Playback::Copy Playback::copy() const
{
    const scene::TimedChange& last = scene_.changes().back();
    return Copy{scene_.record(), scenario_, stop_,    tick(),
                edits(),         last.tick, scene_.describe(last.change)};
}

void Playback::keep(Copy copy)
{
    if (copies_.size() >= most_copies)
    {
        copies_.erase(copies_.begin());
    }
    copies_.push_back(std::move(copy));
    ++kept_;
}

// What was recorded from the step of the change on belongs to another run now, the one of
// that step included, which was of before it. The trails never go past this step.
void Playback::has_changed(std::size_t kept)
{
    counted_ = touches_ = 0; // the list is another one
    ++version_;
    const auto forget_from = [](auto& record, std::uint64_t first) {
        first == 0 ? record.clear() : record.forget_after(first - 1);
    };
    forget_from(history_, scene_.reached());
    forget_from(trails_, tick());
    since_.erase(since_.upper_bound(kept), since_.end());
    for (auto& [count, since] : since_)
    {
        since.speeds.forget_after(scene_.reached());
    }
    readouts_.reset();
    failure_ = StepStatus::Ok; // the next step is another one
    sample(true);
}

std::vector<scene::Problem> Playback::edit_recipe(scene::Recipe recipe, const std::string& field)
{
    return scene_.set_recipe(std::move(recipe), field);
}

std::vector<scene::Problem> Playback::remove_recipe(scene::Id id)
{
    return scene_.remove_recipe(id);
}

void Playback::undo(double now)
{
    if (scene_.undoes_edit())
    {
        scene_.undo_near(); // and nothing in the run is touched
    }
    else if (scene_.can_undo())
    {
        play_on_ = target_ ? play_on_ : state() == RunState::Running;
        pacer_.set_paused(true, now, tick());
        const std::uint64_t to = scene_.undo_near();
        has_changed(count_acts(scene_.changes(), 0, scene_.changes().size()));
        head_for(to, now);
    }
}

void Playback::redo(double now)
{
    if (scene_.redoes_edit())
    {
        scene_.redo_near();
    }
    else if (scene_.can_redo())
    {
        play_on_ = target_ ? play_on_ : state() == RunState::Running;
        pacer_.set_paused(true, now, tick());
        const std::size_t kept = count_acts(scene_.changes(), 0, scene_.changes().size());
        const std::uint64_t to = scene_.redo_near();
        has_changed(kept);
        head_for(to, now);
    }
}

namespace
{
// How things are built is no part of a run, so a copy of one goes on with the recipes as they
// stand now. One that was taken out stays only where the copy has built with it.
scene::Record with_recipes_of(const scene::Scene& now, scene::Record record)
{
    std::vector<scene::Recipe> recipes = now.recipes;
    for (scene::Recipe& old : record.start.recipes)
    {
        const bool used =
            !old.built.empty() ||
            std::any_of(record.changes.begin(), record.changes.end(), [&](const auto& c) {
                const auto* const build = std::get_if<scene::Build>(&c.change);
                return build != nullptr && build->recipe == old.id;
            });
        if (used && scene::find_recipe(now, old.id) == nullptr)
        {
            recipes.push_back(std::move(old));
        }
    }
    record.start.recipes = std::move(recipes);
    record.start.last_id = std::max(record.start.last_id, now.last_id);
    return record;
}
} // namespace

bool Playback::open_copy(std::size_t which, double now)
{
    if (which >= copies_.size())
    {
        return false;
    }
    const Copy copy = copies_[which];
    Begun begun = started(with_recipes_of(scene_.start(), copy.record), copy.scenario, limit_, now);
    if (!begun.run)
    {
        return false;
    }
    Playback& there = *begun.run;
    there.copies_ = copies_;
    if (scene_.changes().empty())
    {
        there.copies_.erase(there.copies_.begin() + static_cast<std::ptrdiff_t>(which));
    }
    else
    {
        there.copies_[which] = this->copy();
    }
    there.kept_ = kept_;
    there.keep_saved(*this);
    there.version_ = version_ + 1;
    there.stop_ = copy.stop;
    there.set_speed(speed(), now); // its steps may have another size
    *this = std::move(there);
    head_for(copy.tick, now);
    return true;
}

std::size_t Playback::edits() const
{
    std::size_t count = 0;
    std::uint64_t group = 0; // their numbers begin at 1 and never go down
    for (const scene::TimedChange& change : scene_.changes())
    {
        count += count == 0 || change.group != group ? 1U : 0U;
        group = change.group;
    }
    return count;
}

std::string Playback::changes_text() const
{
    std::string out;
    for (const scene::TimedChange& change : scene_.changes())
    {
        out += "Step " + std::to_string(change.tick) + ": " +
               scene_.describe(change.change, true) + '\n';
    }
    return out;
}

// Ends the way to a moment, when it is reached.
void Playback::arrive(double now)
{
    if (target_ != tick())
    {
        return;
    }
    target_.reset();
    sample(true);
    if (play_on_ && !(stop_ && tick() >= *stop_))
    {
        pacer_.set_paused(false, now, tick());
    }
}

void Playback::set_speed_exponent(int exponent, double now)
{
    speed_exponent_ = std::clamp(exponent, -max_speed_exponent, max_speed_exponent);
    pacer_.set_speed(std::ldexp(1.0, speed_exponent_), now, tick());
}

void Playback::set_speed(double speed, double now)
{
    const double factor = std::log2(speed / usual_speed_);
    set_speed_exponent(static_cast<int>(std::lround(
                           std::clamp(factor, -1.0 * max_speed_exponent, 1.0 * max_speed_exponent))),
                       now);
}

double Playback::speed() const
{
    return std::ldexp(usual_speed_, speed_exponent_);
}

std::string Playback::speed_text() const
{
    if (usual_speed_ != 1.0)
    {
        return run_layer::format_span(speed());
    }
    const std::string times = speed_exponent_ < 0 ? "1/" + std::to_string(1 << -speed_exponent_)
                                                  : std::to_string(1 << speed_exponent_);
    return times + ' ' + unit(run_layer::dimension::time);
}

std::string Playback::clock_text() const
{
    return clock_text(tick());
}

std::string Playback::clock_text(std::uint64_t tick) const
{
    return usual_speed_ != 1.0 ? run_layer::format_clock(time_at(tick)) : std::string{};
}

void Playback::advance(double now, std::optional<double> budget)
{
    const auto start = std::chrono::steady_clock::now();
    const auto out_of_time = [&] {
        return budget &&
               std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >
                   *budget;
    };
    if (target_)
    {
        for (bool first = true; target_ && tick() < *target_ && (first || !out_of_time());
             first = false)
        {
            if (!step_once(false))
            {
                return;
            }
        }
        arrive(now);
        return;
    }
    if (state() != RunState::Running)
    {
        return;
    }
    std::uint64_t due = pacer_.due(now, tick());
    bool cut = false;
    const std::uint64_t cap = frame_cap(speed());
    if (due > cap)
    {
        due = cap;
        cut = true;
    }
    for (std::uint64_t k = 0; k < due; ++k)
    {
        if (k > 0 && out_of_time())
        {
            cut = true;
            break;
        }
        if (!step_once(false))
        {
            return;
        }
        if (stop_ && tick() >= *stop_)
        {
            pacer_.set_paused(true, now, tick());
            sample(true);
            return;
        }
    }
    if (cut)
    {
        pacer_.rebase(now, tick());
    }
    if (cut || pacer_.behind())
    {
        behind_until_ = now + 0.5; // held, so a person can read it
    }
}

bool Playback::step_once(bool single)
{
    const std::size_t done = scene_.done();
    const malloy::sim_core::StepResult result = scene_.step();
    if (!result.ok())
    {
        failure_ = result.status;
        target_.reset();
        scene_.go_near(tick()); // it goes nowhere from here
        return false;
    }
    version_ += scene_.done() != done ? 1 : 0;
    readouts_.reset();
    sample(single);
    return true;
}

// The trails and the plots, every so many steps. `always` is for the ones a person
// chose, or that a run ends at.
void Playback::sample(bool always)
{
    remember();
    const bool due = history_.due(tick());
    if (due && leaves_trails())
    {
        trails_.record(tick(), build_frame(worlds(), view3d::Bounds{}),
                       worlds().ids(run_layer::EntityKind::Body));
    }
    const std::vector<std::uint64_t>& known = history_.ticks();
    if ((due || always) && (known.empty() || tick() > known.back()))
    {
        std::vector<run_layer::Quantity> rows = readouts();
        const std::vector<run_layer::Quantity> single = scene::of_things(worlds());
        rows.insert(rows.end(), single.begin(), single.end());
        history_.record(tick(), time(), scene::with_answers(std::move(rows), answers()));
    }
    if (const auto here = since_.find(touches()); (due || always) && here != since_.end())
    {
        here->second.speeds.record(tick(), worlds());
    }
    if (always && tick() == 0)
    {
        first_ = readouts();
    }
}

const std::vector<run_layer::Quantity>& Playback::readouts() const
{
    if (!readouts_)
    {
        readouts_ = scene_.readouts();
    }
    return *readouts_;
}

std::uint64_t Playback::end() const
{
    const std::uint64_t far = std::max({scene_.reached(), tick(), target_.value_or(0)});
    if (stop_ && *stop_ >= far)
    {
        return *stop_;
    }
    return far + far / 8 + 1;
}

bool Playback::leaves_trails() const
{
    return worlds().nbody() != nullptr || worlds().charges() != nullptr;
}

std::string Playback::unit(const run_layer::Dimension& dimension) const
{
    return run_layer::unit_label(dimension, scene_.start().units);
}

namespace
{
void as_people_say(const scene::Worlds& worlds, std::vector<run_layer::Quantity>& rows)
{
    if (worlds.pipes() != nullptr)
    {
        std::transform(rows.begin(), rows.end(), rows.begin(), run_layer::in_daily_units);
    }
}
} // namespace

bool Shown::refresh(const Playback& run, scene::Id selection, double now)
{
    const RunState state = run.state();
    const bool moved = run.tick() != tick_;
    const bool under_way = state == RunState::Running || state == RunState::Going;
    // `now` can be before the last reading only if the clock is not one; the reading
    // is then due, never stuck.
    const bool in_time = now - read_at_ >= interval || now < read_at_;
    const bool due = !read_ || state != state_ || selection != selection_ ||
                     run.version() != version_ ||
                     (moved && (!under_way || in_time));
    if (!due)
    {
        return false;
    }
    read_ = true;
    state_ = state;
    version_ = run.version();
    selection_ = selection;
    tick_ = run.tick();
    read_at_ = now;
    readouts_ = run.readouts();
    changes_ = run_layer::changes(run.first_readouts(), readouts_);
    answers_ = run.answers();
    speeds_ = run.speeds();
    if (const auto* gas = run.worlds().particles())
    {
        walls_ = run_layer::wall_impulses(*gas);
    }
    selected_ = run.worlds().has(selection) ? run.scene().inspect(selection) : Rows{};
    as_people_say(run.worlds(), selected_);
    object_ = run.worlds().object(selection);
    look_far(run.worlds());
    return true;
}

void Shown::hold(const Playback& run, const scene::Worlds& worlds)
{
    selected_ = worlds.has(selection_) ? worlds.inspect(selection_, run.scene().names()) : Rows{};
    as_people_say(worlds, selected_);
    object_ = worlds.object(selection_);
    look_far(worlds);
    read_ = false;
}

void Shown::look_far(const scene::Worlds& worlds)
{
    far_.clear();
    for (scene::Worlds::TooFarOut& one : worlds.too_far_out())
    {
        far_.emplace(one.id, std::move(one.text));
    }
}
} // namespace viewer
