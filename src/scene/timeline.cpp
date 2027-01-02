#include <malloy/scene/timeline.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/settings.hpp>

namespace malloy::scene
{
namespace
{
using scenario::EntityKind;
using sim_core::StepStatus;

// However large a run is, the copies for the newest few changes are kept.
constexpr std::size_t max_marks = 16;
constexpr std::size_t min_marks = 4;

bool only_a_name(const Change& change) { return std::holds_alternative<SetName>(change); }

std::size_t total_bytes(const std::vector<Worlds>& copies)
{
    std::size_t total = 0;
    for (const Worlds& copy : copies)
    {
        total += copy.bytes();
    }
    return total;
}

// More groups than anybody makes, and far from the last number there is, so that a run
// that is opened can always be changed.
constexpr std::uint64_t max_groups = max_id / 2;

// What no run could have written: changes out of order, or an object whose number is
// another's.
std::optional<Problem> list_problem(const Scene& start, const std::vector<TimedChange>& changes)
{
    std::set<Id> used{start.science.id};
    for (const Thing& thing : start.things)
    {
        used.insert(thing.id);
    }
    for (std::size_t i = 0; i < changes.size(); ++i)
    {
        if (changes[i].group > max_groups || (i > 0 && (changes[i].tick < changes[i - 1].tick ||
                                                    changes[i].group < changes[i - 1].group)))
        {
            return Problem{no_id, {}, {}, "the changes are not in the order they were made in"};
        }
        if (const Add* const add = std::get_if<Add>(&changes[i].change))
        {
            const Id id = add->thing.id;
            if (id == no_id || id > start.last_id || !used.insert(id).second)
            {
                return Problem{id, label(add->thing), {}, "is added without a number of its own"};
            }
        }
    }
    return std::nullopt;
}
} // namespace

Timeline::Begun Timeline::begin(Record record, Keep keep)
{
    Begun out;
    std::optional<Worlds> worlds = Worlds::make(record.start);
    if (!worlds)
    {
        out.problems = problems(record.start);
        return out;
    }
    if (std::optional<Problem> problem = list_problem(record.start, record.changes))
    {
        out.problems.push_back(std::move(*problem));
        return out;
    }
    out.run =
        Timeline{std::move(record.start), std::move(*worlds), std::move(record.changes), keep};
    return out;
}

Timeline::Begun Timeline::begin(Scene scene) { return begin(Record{std::move(scene), {}}); }

Timeline::Timeline(Scene start, Worlds worlds, std::vector<TimedChange> changes, Keep keep)
    : start_{std::move(start)}, worlds_{std::move(worlds)}, keep_{keep},
      changes_{std::move(changes)}
{
    for (const Thing& thing : start_.things)
    {
        kinds_.emplace(thing.id, thing.object.kind);
    }
    for (const TimedChange& change : changes_)
    {
        if (const Add* const add = std::get_if<Add>(&change.change))
        {
            kinds_.emplace(add->thing.id, add->thing.object.kind);
        }
        last_group_ = std::max(last_group_, change.group);
        stamps_.push_back(++last_stamp_);
    }
    saved_ = stamp();
    kept_.push_back(worlds_);
    load(0);
}

// --- Reading ---

// What an object or the science is called when nobody has given it a name.
std::string Timeline::plain_label(Id id) const
{
    if (id == start_.science.id)
    {
        return scene::label(Science{id, {}, start_.science.settings});
    }
    const auto kind = kinds_.find(id);
    return kind == kinds_.end() ? worlds_.label(id, {})
                                : scene::label(Thing{id, {}, {kind->second, {}}});
}

std::string Timeline::label(Id id) const
{
    return worlds_.has(id) || names_.contains(id) ? worlds_.label(id, names_) : plain_label(id);
}

std::optional<Timeline::Refused> Timeline::refused() const
{
    return refused_.empty()
               ? std::nullopt
               : std::optional{Refused{refused_.begin()->first, refused_.begin()->second}};
}

const Problem* Timeline::refusal(std::size_t change) const
{
    const auto at = refused_.find(change);
    return at == refused_.end() ? nullptr : &at->second;
}

std::string Timeline::describe(const Change& change, bool exact) const
{
    const Units units = start_.units;
    const auto numbers = [&](const std::vector<Real>& values, const scenario::Dimension& dimension)
    {
        std::string out;
        for (const Real value : values)
        {
            out += (out.empty() ? " " : ", ") +
                   (exact ? scenario::format_exact(value) : scenario::format_number(value));
        }
        return dimension == scenario::dimension::none
                   ? out
                   : out + ' ' + scenario::unit_label(dimension, units);
    };
    const std::string who = label(subject(change));
    if (const Add* const add = std::get_if<Add>(&change))
    {
        return "Add " + scene::label(add->thing);
    }
    if (std::holds_alternative<Remove>(change))
    {
        return "Remove " + who;
    }
    if (const SetName* const named = std::get_if<SetName>(&change))
    {
        const std::string plain = plain_label(named->id);
        return named->name.empty() ? plain + " has no name" : "Name " + plain + ' ' + named->name;
    }
    if (const SetSetting* const set = std::get_if<SetSetting>(&change))
    {
        for (const scenario::Setting& row : scenario::settings(start_.science.settings))
        {
            if (row.name == set->name)
            {
                return row.label + numbers(set->values, row.dimension);
            }
        }
        return set->name + numbers(set->values, {});
    }
    if (const Push* const push = std::get_if<Push>(&change))
    {
        return "Push " + who +
               numbers({push->impulse.x, push->impulse.y, push->impulse.z},
                       scenario::dimension::momentum);
    }
    if (const Pour* const pour = std::get_if<Pour>(&change))
    {
        return (pour->volume < Real{0} ? "Take out of " : "Pour into ") + who +
               numbers({std::abs(pour->volume)}, scenario::dimension::volume);
    }
    const Set& set = std::get<Set>(change);
    if (set.field == "turn" && set.values.size() == 4)
    {
        const Real degrees = scenario::degrees_of(set.values[3]);
        return who + ": turned " +
               (exact ? scenario::format_exact(degrees) : scenario::format_number(degrees)) +
               " degrees about" + numbers({set.values[0], set.values[1], set.values[2]}, {});
    }
    const auto kind = kinds_.find(set.id);
    const std::optional<std::size_t> place =
        kind == kinds_.end() ? std::nullopt : scenario::field_of(kind->second, set.field);
    if (!place)
    {
        return who + ": " + set.field + numbers(set.values, {});
    }
    const scenario::Field& field = scenario::fields(kind->second)[*place];
    if (kind->second == scenario::ObjectKind::Pipe && field.index && set.values.size() == 1 &&
        set.values[0] == Real{no_id})
    {
        return who + ": " + field.label + " the open air";
    }
    const bool an_id = field.index && set.values.size() == 1 && set.values[0] >= Real{1} &&
                       set.values[0] <= static_cast<Real>(max_id);
    return who + ": " + field.label +
           (an_id ? ' ' + label(static_cast<Id>(set.values[0]))
                  : numbers(set.values, field.dimension));
}

Scene Timeline::now() const
{
    Scene out;
    out.name = start_.name;
    out.notes = start_.notes;
    out.units = start_.units;
    out.last_id = start_.last_id;
    out.science.id = start_.science.id;
    const auto name = names_.find(out.science.id);
    out.science.name = name == names_.end() ? std::string{} : name->second;
    out.science.settings = scenario::make_draft(worlds_.moment()).settings;
    out.science.settings.steps = start_.science.settings.steps;
    out.science.settings.output_every = start_.science.settings.output_every;
    out.things = worlds_.things(names_);
    return out;
}

std::vector<Print> Timeline::prints() const
{
    std::map<std::uint64_t, std::uint64_t> all;
    for (const Worlds& copy : kept_)
    {
        all.emplace(copy.tick_count(), copy.print());
    }
    all.erase(0); // the start itself
    if (!differs_)
    {
        all.insert(expected_.upper_bound(reached_), expected_.end());
    }
    // The last in each of 16 stretches of the same number of steps, so that the many copies
    // of a run that has just begun leave those ahead their places.
    std::vector<Print> out;
    const std::uint64_t stretch = all.empty() ? 1 : all.rbegin()->first / 16 + 1;
    for (const auto& [tick, bits] : all)
    {
        if (!out.empty() && out.back().tick / stretch == tick / stretch)
        {
            out.pop_back();
        }
        out.push_back({tick, bits});
    }
    return out;
}

void Timeline::expect(const std::vector<Print>& prints)
{
    for (const Print& print : prints)
    {
        expected_.insert_or_assign(print.tick, print.bits);
    }
}

void Timeline::take_name(const Change& change)
{
    const auto give = [&](Id id, const std::string& name) {
        if (name.empty())
        {
            names_.erase(id);
        }
        else
        {
            names_[id] = name;
        }
    };
    if (const Add* const add = std::get_if<Add>(&change))
    {
        give(add->thing.id, add->thing.name);
    }
    else if (const SetName* const named = std::get_if<SetName>(&change))
    {
        give(named->id, named->name);
    }
}

// The names as the start and the changes made so far give them.
void Timeline::find_names()
{
    names_.clear();
    take_name(SetName{start_.science.id, start_.science.name});
    for (const Thing& thing : start_.things)
    {
        take_name(Add{thing});
    }
    for (std::size_t i = 0; i < done_; ++i)
    {
        if (!refused_.contains(i))
        {
            take_name(changes_[i].change);
        }
    }
}

// Says who each problem is about by the name it has here, or was about to get.
std::vector<Problem> Timeline::named(std::vector<Problem> found,
                                     const std::vector<Change>& group) const
{
    Names names = names_;
    for (const Change& change : group)
    {
        if (const Add* const add = std::get_if<Add>(&change);
            add != nullptr && !add->thing.name.empty())
        {
            names[add->thing.id] = add->thing.name;
        }
    }
    for (Problem& problem : found)
    {
        const auto name = names.find(problem.id);
        if (name != names.end() && name_error(name->second).empty())
        {
            problem.who = name->second;
        }
    }
    return found;
}

// --- Running ---

StepStatus Timeline::go_to(std::uint64_t tick)
{
    go_near(tick);
    end_field();
    return arrive_at(tick);
}

void Timeline::go_near(std::uint64_t tick)
{
    if (tick <= this->tick())
    {
        heading_.reset();
    }
    if (tick < this->tick())
    {
        end_field();
        load(tick);
    }
}

// Takes the steps that lead on to a tick.
StepStatus Timeline::arrive_at(std::uint64_t tick)
{
    while (this->tick() < tick)
    {
        const sim_core::StepResult result = step();
        if (!result.ok())
        {
            heading_.reset();
            return result.status;
        }
    }
    heading_.reset();
    return StepStatus::Ok;
}

sim_core::StepResult Timeline::step()
{
    const sim_core::StepResult result = worlds_.step();
    if (result.ok())
    {
        arrive();
    }
    return result;
}

// The run has just come to a tick. Keeps a copy when one is due, and does what was
// changed there.
void Timeline::arrive()
{
    const std::uint64_t now = tick();
    if (const auto print = expected_.find(now);
        print != expected_.end() && !differs_ && print->second != worlds_.print())
    {
        differs_ = now;
    }
    if (now % spacing_ == 0 && now > kept_.back().tick_count())
    {
        keep();
    }
    make_changes();
    reached_ = std::max(reached_, now);
    if (heading_ && now >= *heading_)
    {
        heading_.reset();
    }
}

// Does what was changed at this tick, and keeps the run as it was before that.
void Timeline::make_changes()
{
    if (done_ < changes_.size() && changes_[done_].tick == tick())
    {
        mark();
    }
    for (; done_ < changes_.size() && changes_[done_].tick == tick(); ++done_)
    {
        make_change(done_);
    }
}

// It was taken in this very state before, so it is taken again, but for a record from
// somewhere else.
void Timeline::make_change(std::size_t index)
{
    const Change& change = changes_[index].change;
    const std::vector<Problem> found = worlds_.apply(change);
    if (found.empty())
    {
        refused_.erase(index);
        take_name(change);
    }
    else
    {
        refused_.insert_or_assign(index, named(found, {change}).front());
    }
}

// The place of the first change at or after a tick.
std::size_t Timeline::first_at(std::uint64_t tick) const
{
    const auto at =
        std::lower_bound(changes_.begin(), changes_.end(), tick,
                         [](const TimedChange& c, std::uint64_t t) { return c.tick < t; });
    return static_cast<std::size_t>(at - changes_.begin());
}

// --- Copies ---

void Timeline::keep()
{
    kept_.push_back(worlds_);
    while (kept_.size() > 2 && (kept_.size() > keep_.copies || total_bytes(kept_) > keep_.bytes))
    {
        spacing_ *= 2;
        std::erase_if(kept_, [&](const Worlds& w) { return w.tick_count() % spacing_ != 0; });
    }
}

// The run on arrival at this tick, or null when nothing was changed here.
const Worlds* Timeline::marked() const
{
    const auto at = std::find_if(marks_.begin(), marks_.end(),
                                 [&](const Worlds& w) { return w.tick_count() == tick(); });
    return at == marks_.end() ? nullptr : &*at;
}

// Keeps the run as it is on arrival at a tick where something is about to be changed.
// There is such a copy of this tick for as long as the run stands at it.
void Timeline::mark()
{
    if (marked() != nullptr)
    {
        return;
    }
    const auto later = [&](const Worlds& w) { return w.tick_count() > tick(); };
    marks_.insert(std::find_if(marks_.begin(), marks_.end(), later), worlds_);
    while (marks_.size() > max_marks ||
           (marks_.size() > min_marks && total_bytes(marks_) > keep_.bytes))
    {
        marks_.erase(marks_.begin() + (marks_.front().tick_count() == tick() ? 1 : 0));
    }
}

// What was computed after a tick belongs to a future that will not come.
void Timeline::forget_after(std::uint64_t tick)
{
    const auto later = [&](const Worlds& w) { return w.tick_count() > tick; };
    if (std::erase_if(kept_, later) > 0)
    {
        spacing_ = 1; // for the new future, and keep() widens it again
    }
    std::erase_if(marks_, later);
    reached_ = std::min(reached_, tick);
    expected_.erase(expected_.upper_bound(tick), expected_.end());
    if (differs_ && *differs_ > tick)
    {
        differs_.reset();
    }
}

// The nearest copy at or before a tick.
const Worlds& Timeline::nearest(std::uint64_t tick) const
{
    const Worlds* best = &kept_.front(); // tick 0 is always kept
    for (const std::vector<Worlds>* const copies : {&kept_, &marks_})
    {
        for (const Worlds& copy : *copies)
        {
            if (copy.tick_count() <= tick && copy.tick_count() > best->tick_count())
            {
                best = &copy;
            }
        }
    }
    return *best;
}

// Goes there, with the changes made there.
void Timeline::load(std::uint64_t tick)
{
    worlds_ = nearest(tick);
    done_ = first_at(worlds_.tick_count());
    find_names();
    make_changes();
}

// --- Changing ---

Id Timeline::new_id()
{
    if (start_.last_id >= max_id)
    {
        return no_id;
    }
    given_.insert(++start_.last_id);
    return start_.last_id;
}

std::vector<Problem> Timeline::change(Change one, const std::string& field)
{
    std::vector<Change> group;
    group.push_back(std::move(one));
    return change(std::move(group), field);
}

std::vector<Problem> Timeline::change(std::vector<Change> group, const std::string& field)
{
    if (group.empty())
    {
        return {};
    }
    if (heading_ && arrive_at(*heading_) != StepStatus::Ok)
    {
        return {Problem{no_id, {}, {}, "the run stopped before it came to where this belongs"}};
    }
    std::set<Id> used;
    bool names_only = true;
    for (const Change& change : group)
    {
        names_only = names_only && only_a_name(change);
        const Add* const add = std::get_if<Add>(&change);
        if (add != nullptr &&
            (!given_.contains(add->thing.id) || !used.insert(add->thing.id).second))
        {
            return {Problem{
                add->thing.id, scene::label(add->thing), {}, "needs a new number of its own"}};
        }
    }

    // A value set again in the same field at the same tick: the one before it goes.
    const bool joins = !field.empty() && field == field_ && done_ > 0 && done_ == changes_.size();
    std::size_t gone = 0;
    if (joins && group.size() <= changes_.size())
    {
        const auto last = changes_.end() - static_cast<std::ptrdiff_t>(group.size());
        const bool all = std::equal(last, changes_.end(), group.begin(),
                                    [&](const TimedChange& before, const Change& after)
                                    {
                                        return before.tick == tick() &&
                                               before.group == last_group_ &&
                                               same_target(before.change, after);
                                    });
        gone = all && marked() != nullptr ? group.size() : 0;
    }

    Worlds next = gone > 0 ? *marked() : worlds_;
    for (std::size_t i = first_at(tick()); gone > 0 && i < changes_.size() - gone; ++i)
    {
        next.apply(changes_[i].change); // as it was before
    }
    for (const Change& change : group)
    {
        if (std::vector<Problem> found = next.apply(change); !found.empty())
        {
            return named(std::move(found), group);
        }
    }

    if (first_at(tick()) == done_)
    {
        mark(); // nothing has been changed at this tick yet
    }
    if (!names_only || done_ < changes_.size())
    {
        forget_after(tick());
    }
    worlds_ = std::move(next);
    cut_to(done_ - gone);
    last_group_ += joins ? 0 : 1;
    ++last_stamp_;
    for (Change& change : group)
    {
        take_name(change);
        if (const Add* const add = std::get_if<Add>(&change))
        {
            given_.erase(add->thing.id);
            kinds_.emplace(add->thing.id, add->thing.object.kind);
        }
        changes_.push_back(TimedChange{tick(), last_group_, std::move(change)});
        stamps_.push_back(last_stamp_);
    }
    done_ = changes_.size();
    undone_.clear();
    field_ = field;
    return {};
}

// Leaves the first changes of the list, and forgets what was said of the others.
void Timeline::cut_to(std::size_t count)
{
    changes_.resize(count);
    stamps_.resize(count);
    refused_.erase(refused_.lower_bound(count), refused_.end());
}

std::vector<Problem> Timeline::add(scenario::Object object, std::string name, Id* id)
{
    const Id given = new_id();
    std::vector<Problem> found = change(Add{Thing{given, std::move(name), std::move(object)}});
    if (found.empty() && id != nullptr)
    {
        *id = given;
    }
    return found;
}

std::vector<Problem> Timeline::remove(Id id)
{
    std::vector<Change> group = worlds_.removal(id);
    return group.empty() ? change(Remove{id}) : change(std::move(group));
}

// --- Undoing a change ---

std::uint64_t Timeline::undo_near()
{
    end_field();
    const std::uint64_t here = heading_.value_or(tick());
    if (!can_undo())
    {
        return here;
    }
    const auto from = std::find_if(changes_.begin(), changes_.end(), [&](const TimedChange& c) {
        return c.group == changes_.back().group;
    });
    const auto first_of = static_cast<std::size_t>(from - changes_.begin());
    const std::uint64_t first = from->tick;
    std::vector<Undone> taken;
    bool names_only = true;
    for (std::size_t i = first_of; i < changes_.size(); ++i)
    {
        names_only = names_only && only_a_name(changes_[i].change);
        taken.push_back({std::move(changes_[i]), stamps_[i]});
    }
    undone_.push_back(std::move(taken));
    cut_to(first_of);
    done_ = std::min(done_, changes_.size());
    if (names_only)
    {
        find_names();
        return here;
    }
    forget_after(first);
    return head_for(first > here ? here : first, first);
}

std::uint64_t Timeline::redo_near()
{
    end_field();
    const std::uint64_t here = heading_.value_or(tick());
    if (!can_redo())
    {
        return here;
    }
    std::vector<Undone> group = std::move(undone_.back());
    undone_.pop_back();
    const std::uint64_t first = group.front().change.tick;
    const std::uint64_t last = group.back().change.tick;
    bool names_only = true;
    for (Undone& one : group)
    {
        names_only = names_only && only_a_name(one.change.change);
        changes_.push_back(std::move(one.change));
        stamps_.push_back(one.stamp);
    }
    if (names_only)
    {
        for (; done_ < changes_.size() && changes_[done_].tick < tick(); ++done_)
        {
            make_change(done_);
        }
        make_changes();
        return here;
    }
    forget_after(first);
    return head_for(last, first);
}

// Goes near to a tick after the changes of the tick `changed` have become others. The
// run stays as it is when it is on the way there and has not come to them.
std::uint64_t Timeline::head_for(std::uint64_t target, std::uint64_t changed)
{
    if (tick() >= changed || nearest(target).tick_count() > tick())
    {
        load(std::min(target, changed));
    }
    heading_ = target > tick() ? std::optional{target} : std::nullopt;
    return target;
}

void Timeline::head_for(std::uint64_t tick)
{
    heading_ = tick > this->tick() ? std::optional{tick} : std::nullopt;
}

void Timeline::mark_saved()
{
    saved_ = stamp();
    end_field();
}
} // namespace malloy::scene
