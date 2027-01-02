#include <malloy/nodes/rebuild.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <tuple>
#include <unordered_map>
#include <utility>

#include <malloy/nodes/text.hpp>
#include <malloy/scenario/draft.hpp>

namespace malloy::nodes
{
namespace
{
using scenario::ObjectKind;
using scene::Id;

// A field as a Set names it, with its values. An axis and an angle are one, "turn".
struct FieldValues
{
    std::string name;
    std::vector<Real> values;
};
std::vector<FieldValues> fields_of(const scenario::Object& object)
{
    std::vector<FieldValues> out;
    std::size_t at = 0;
    for (const scenario::Field& field : scenario::fields(object.kind))
    {
        const std::string_view names = field.names;
        const std::string name{names.substr(0, names.find(' '))};
        const auto from = object.values.begin() + static_cast<std::ptrdiff_t>(at);
        std::vector<Real> values(from, from + static_cast<std::ptrdiff_t>(field.count));
        at += field.count;
        if (name == "angle" && !out.empty() && out.back().name == "turn")
        {
            out.back().values.push_back(values.front());
            continue;
        }
        if (!field.index) // the ends of a spring are items here, and no numbers yet
        {
            out.push_back({name == "axisx" ? "turn" : name, std::move(values)});
        }
    }
    return out;
}

// What a run tells of the things of one recipe: what the nodes gave them the last time, and
// what hands have done since.
struct Known
{
    std::unordered_map<std::string, Item> gave; // by the item, as the nodes gave it
    std::set<std::string> unsure;               // those of `gave` of which only the kind is known
    std::set<std::string> along;                // springs that hands took out with what they held
    std::set<std::pair<Id, std::string>> hands; // fields by their names, and "name"
};

// Where the nodes put something and how it went there. A run changes these by itself.
bool moves(const std::string& field)
{
    return field == "px" || field == "vx" || field == "turn" || field == "wx";
}

// The same but for the last digits, which another computer rounds in another way. Where it was
// worked out from larger numbers, such as how far out the others are, those are the last digits
// of `from`.
bool alike(const std::vector<Real>& a, const std::vector<Real>& b, Real from)
{
    Real scale{0.0};
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        scale = std::max({scale, std::abs(a[i]), std::abs(b[i])});
    }
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        if (!(std::abs(a[i] - b[i]) <= std::max(Real{1e-12} * scale, Real{1e-15} * from)))
        {
            return false;
        }
    }
    return true;
}

// The things that a spring of a run holds, by their Ids.
std::pair<Id, Id> ends_of(const scenario::Object& spring)
{
    return {static_cast<Id>(scenario::values_of(spring, "a")[0]),
            static_cast<Id>(scenario::values_of(spring, "b")[0])};
}
// The same two, in either order.
bool same_ends(const Item& one, const Item& other)
{
    return (one.a == other.a && one.b == other.b) || (one.a == other.b && one.b == other.a);
}

// The turn that an axis and an angle stand for.
std::vector<Real> turn_of(const std::vector<Real>& turn)
{
    const Real length = std::hypot(turn[0], turn[1], turn[2]);
    const Real half = length > Real{0} ? turn[3] / 2 : Real{0};
    const Real by = length > Real{0} ? std::sin(half) / length : Real{0};
    return {turn[0] * by, turn[1] * by, turn[2] * by, std::cos(half)};
}

// Whether a field says the same thing twice. One turn can be written in many ways, and a plane
// looks along its normal however long that is.
bool same_value(const std::string& field, std::vector<Real> a, std::vector<Real> b, Real from)
{
    if (field == "turn" && a.size() == 4 && b.size() == 4)
    {
        a = turn_of(a);
        b = turn_of(b);
        if (alike(a, b, 1))
        {
            return true;
        }
        std::ranges::transform(b, b.begin(), std::negate{}); // the same turn
        return alike(a, b, 1);
    }
    if (field == "nx")
    {
        for (std::vector<Real>* const normal : {&a, &b})
        {
            const Real length = std::hypot((*normal)[0], (*normal)[1], (*normal)[2]);
            for (Real& value : *normal)
            {
                value /= length;
            }
        }
    }
    return alike(a, b, from);
}

class Reading
{
public:
    Reading(const scene::Timeline& run, Id recipe) : run_{run}, recipe_{recipe} {}

    Known read(const Scripts& scripts, const Limits& limits)
    {
        from_start(scripts, limits);
        const std::vector<scene::TimedChange>& all = run_.changes();
        std::set<std::uint64_t> builds; // the groups that this recipe made
        for (std::size_t i = 0; i < run_.done(); ++i)
        {
            const auto* const build = std::get_if<scene::Build>(&all[i].change);
            if (build != nullptr && build->recipe == recipe_)
            {
                builds.insert(all[i].group);
            }
        }
        for (std::size_t i = 0; i < run_.done(); ++i)
        {
            if (i == 0 || all[i].group != all[i - 1].group)
            {
                left_.clear();
                lost_.clear();
                for (std::size_t k = i; k < run_.done() && all[k].group == all[i].group; ++k)
                {
                    if (std::holds_alternative<scene::Remove>(all[k].change))
                    {
                        lost_.insert(scene::subject(all[k].change));
                    }
                }
            }
            if (run_.refusal(i) == nullptr)
            {
                builds.contains(all[i].group) ? built(all[i].change) : by_hand(all[i].change);
            }
        }
        return std::move(known_);
    }

private:
    // What was there when the run began has lost what the nodes gave it: it has moved since.
    // So that is worked out again from the text it was built from. Where that fails, as with a
    // script that may not run here, its values are left alone.
    void from_start(const Scripts& scripts, const Limits& limits)
    {
        const scene::Scene& start = run_.start();
        const scene::Recipe* const recipe = scene::find_recipe(start, recipe_);
        Document document;
        Built built;
        if (recipe != nullptr && read_document(recipe->built, document, limits).empty())
        {
            built = build(document, start, scripts, limits);
        }
        for (Item& item : built.items)
        {
            std::string name = item.item;
            known_.gave.emplace(std::move(name), std::move(item));
        }
        for (const scene::Thing& thing : start.things)
        {
            if (thing.object.kind == ObjectKind::Spring)
            {
                ends_[thing.id] = ends_of(thing.object);
            }
            if (thing.origin.recipe == recipe_)
            {
                items_[thing.id] = thing.origin.item;
            }
        }
        for (const scene::Thing& thing : start.things)
        {
            if (thing.origin.recipe != recipe_)
            {
                continue;
            }
            Item here = item_of(thing);
            const auto [at, unknown] = known_.gave.emplace(thing.origin.item, here);
            if (unknown)
            {
                known_.unsure.insert(thing.origin.item);
                continue;
            }
            // And what stands there in another way than the nodes gave it was a hand.
            Item& gave = at->second;
            if (here.name != gave.name)
            {
                known_.hands.emplace(thing.id, "name");
            }
            if (same_ends(here, gave))
            {
                gave.a = here.a; // it may be the other way round
                gave.b = here.b;
            }
            else
            {
                for (const auto& [field, is, was] :
                     {std::tuple{"a", &here.a, &gave.a}, std::tuple{"b", &here.b, &gave.b}})
                {
                    if (*is != *was)
                    {
                        known_.hands.emplace(thing.id, field);
                    }
                }
            }
            const std::vector<FieldValues> is = fields_of(here.object);
            const std::vector<FieldValues> was = fields_of(gave.object);
            for (const FieldValues& field : is)
            {
                // By name, since a box with moments that were typed has other fields.
                const auto before = std::ranges::find(was, field.name, &FieldValues::name);
                if (before != was.end() && !moves(field.name) &&
                    !same_value(field.name, field.values, before->values, 0))
                {
                    known_.hands.emplace(thing.id, field.name);
                }
            }
        }
        // A spring that is out went with a bead where one that it held is out as well.
        std::set<std::string> there;
        for (const auto& [id, item] : items_)
        {
            there.insert(item);
        }
        for (const auto& [name, item] : known_.gave)
        {
            if (item.object.kind == ObjectKind::Spring && !there.contains(name) &&
                (!there.contains(item.a) || !there.contains(item.b)))
            {
                known_.along.insert(name);
            }
        }
    }

    void built(const scene::Change& change)
    {
        if (const auto* const add = std::get_if<scene::Add>(&change))
        {
            added(add->thing);
            return;
        }
        const Id id = scene::subject(change);
        const auto at = items_.find(id);
        const auto gave = at == items_.end() ? known_.gave.end() : known_.gave.find(at->second);
        if (gave == known_.gave.end())
        {
            return;
        }
        Item& item = gave->second;
        if (const auto* const set = std::get_if<scene::Set>(&change))
        {
            std::size_t done = 0; // a turn has two fields
            for (const char* const field :
                 {set->field == "turn" ? "axisx" : set->field.c_str(), "angle"})
            {
                for (Real& value : scenario::values_of(item.object, field))
                {
                    value = done < set->values.size() ? set->values[done++] : value;
                }
            }
        }
        else if (const auto* const name = std::get_if<scene::SetName>(&change))
        {
            item.name = name->name;
        }
        else if (std::holds_alternative<scene::Remove>(change))
        {
            left_.insert_or_assign(gave->first, std::pair{id, std::move(item)});
            known_.gave.erase(gave);
            items_.erase(at);
        }
    }

    void added(const scene::Thing& thing)
    {
        if (thing.object.kind == ObjectKind::Spring)
        {
            ends_[thing.id] = ends_of(thing.object);
        }
        if (thing.origin.recipe != recipe_)
        {
            return;
        }
        items_[thing.id] = thing.origin.item;
        known_.along.erase(thing.origin.item);
        Item item = item_of(thing);
        const auto left = left_.find(item.item);
        if (left != left_.end() && left->second.second.object.kind == ObjectKind::Spring &&
            thing.object.kind == ObjectKind::Spring)
        {
            goes_on(left->second.first, left->second.second, thing.id, item);
        }
        else
        {
            known_.unsure.erase(item.item);
        }
        known_.gave.insert_or_assign(thing.origin.item, std::move(item));
    }

    // A spring that the nodes join to something else is taken out and put in again. What hands
    // did to it is still there, and is no value of the nodes.
    void goes_on(Id before, const Item& gave, Id id, Item& item)
    {
        const auto hand = [&](const std::string& field)
        {
            const bool is = known_.hands.contains({before, field});
            if (is)
            {
                known_.hands.emplace(id, field);
            }
            return is;
        };
        if (hand("name"))
        {
            item.name = gave.name;
        }
        for (const scenario::Field& field : scenario::fields(ObjectKind::Spring))
        {
            if (!field.index && hand(field.names))
            {
                std::ranges::copy(scenario::values_of(gave.object, field.names),
                                  scenario::values_of(item.object, field.names).begin());
            }
        }
        // An end that hands moved is theirs for as long as it stays where they put it.
        const std::pair<Id, Id> was = ends_[before];
        const std::pair<Id, Id> is = ends_[id];
        if (was.first == is.first && hand("a"))
        {
            item.a = gave.a;
        }
        if (was.second == is.second && hand("b"))
        {
            item.b = gave.b;
        }
    }

    void by_hand(const scene::Change& change)
    {
        const Id id = scene::subject(change);
        if (const auto* const add = std::get_if<scene::Add>(&change))
        {
            if (add->thing.object.kind == ObjectKind::Spring)
            {
                ends_[id] = ends_of(add->thing.object);
            }
        }
        else if (const auto* const set = std::get_if<scene::Set>(&change))
        {
            known_.hands.emplace(id, set->field);
            if (const auto ends = ends_.find(id); ends != ends_.end() && set->values.size() == 1)
            {
                const Id to = static_cast<Id>(set->values.front());
                ends->second.first = set->field == "a" ? to : ends->second.first;
                ends->second.second = set->field == "b" ? to : ends->second.second;
            }
        }
        else if (std::holds_alternative<scene::SetName>(change))
        {
            known_.hands.emplace(id, "name");
        }
        else if (std::holds_alternative<scene::Remove>(change) && ends_.contains(id) &&
                 items_.contains(id))
        {
            const auto [a, b] = ends_.at(id);
            if (lost_.contains(a) || lost_.contains(b))
            {
                known_.along.insert(items_.at(id));
            }
        }
    }

    Item item_of(const scene::Thing& thing) const
    {
        Item item{thing.origin.item, thing.name, thing.object, {}, {}};
        if (thing.object.kind == ObjectKind::Spring)
        {
            const auto [a, b] = ends_of(thing.object);
            item.a = name_of(a);
            item.b = name_of(b);
        }
        return item;
    }
    std::string name_of(Id id) const
    {
        const auto at = items_.find(id);
        return at == items_.end() ? std::string{} : at->second;
    }

    const scene::Timeline& run_;
    Id recipe_;
    Known known_;
    std::unordered_map<Id, std::string> items_;
    std::unordered_map<Id, std::pair<Id, Id>> ends_; // of every spring, where it is now
    // Of the group that is being read: what the nodes took out of it, and all that left.
    std::unordered_map<std::string, std::pair<Id, Item>> left_;
    std::set<Id> lost_;
};

class Rebuild
{
public:
    Rebuild(scene::Timeline& run, Id recipe, Known known, const Built& after)
        : run_{run}, recipe_{recipe}, known_{std::move(known)}
    {
        for (const Item& item : after.items)
        {
            new_.emplace(item.item, &item);
            for (const auto& [field, scale] : {std::pair{"px", &places_}, {"vx", &speeds_}})
            {
                for (const Real value : scenario::values_of(item.object, field))
                {
                    *scale = std::max(*scale, std::abs(value));
                }
            }
        }
        for (scene::Thing& thing : run.now().things) // with their names and where they are from
        {
            if (thing.origin.recipe == recipe)
            {
                std::string item = thing.origin.item;
                if (live_.contains(item))
                {
                    // Only a damaged file has two of one name. This one is nobody's, and goes.
                    item += '\n' + std::to_string(thing.id);
                }
                live_.emplace(std::move(item), std::move(thing));
            }
        }
    }

    Rebuilt make(const Built& after)
    {
        for (const auto& [item, live] : live_)
        {
            if (!stays(item, live))
            {
                gone_.insert(live.id);
            }
        }
        // First the things that springs hold, then the springs.
        for (const bool springs : {false, true})
        {
            for (const Item& item : after.items)
            {
                if ((item.object.kind == ObjectKind::Spring) == springs)
                {
                    mend(item);
                    put_in(item);
                }
            }
        }
        take_out();
        // The world looks at each change by itself, so none of them may ask more of it than
        // what was there or what will be there: what goes goes first, then things get heavier
        // and springs softer, then what is new comes, and springs come last.
        std::vector<scene::Change>& all = out_.changes;
        for (std::vector<scene::Change>* const part :
             {&springs_out_, &out_of_it_, &easing_, &in_, &sets_, &springs_in_})
        {
            all.insert(all.end(), std::make_move_iterator(part->begin()),
                       std::make_move_iterator(part->end()));
        }
        return std::move(out_);
    }

private:
    // What the nodes gave under this name the last time, or null.
    const Item* gave(const std::string& item) const
    {
        const auto at = known_.gave.find(item);
        return at == known_.gave.end() ? nullptr : &at->second;
    }
    // Whether somebody took out what the nodes call this.
    bool is_out(const std::string& item) const
    {
        return gave(item) != nullptr && !live_.contains(item);
    }

    // Whether a thing that is there goes on as the one that the nodes give now. A box or a ball
    // whose moments were typed is a body in the world, so the nodes know its kind better.
    bool stays(const std::string& item, const scene::Thing& live) const
    {
        const auto now = new_.find(item);
        if (now == new_.end())
        {
            return false;
        }
        const ObjectKind kind = now->second->object.kind;
        const Item* const before = gave(item);
        const ObjectKind is = live.object.kind;
        const bool typed =
            (is == ObjectKind::RigidBody3 &&
             (kind == ObjectKind::Box3 || kind == ObjectKind::Sphere3)) ||
            (is == ObjectKind::Shape3 && kind == ObjectKind::Box3);
        return (before == nullptr || before->object.kind == kind ||
                known_.unsure.contains(item)) &&
               (live.object.kind == kind || typed);
    }

    // The Id that an item has after this, or nothing when hands have taken it out.
    std::optional<Id> id_of(const std::string& item) const
    {
        if (const auto made = made_.find(item); made != made_.end())
        {
            return made->second;
        }
        const auto live = live_.find(item);
        return live == live_.end() || gone_.contains(live->second.id)
                   ? std::nullopt
                   : std::optional<Id>{live->second.id};
    }

    void put_in(const Item& item)
    {
        if (id_of(item.item))
        {
            return;
        }
        const bool spring = item.object.kind == ObjectKind::Spring;
        if (is_out(item.item))
        {
            // A spring that went along with what it held comes back when there are two things
            // for it again.
            if (!spring || !known_.along.contains(item.item))
            {
                ++out_.kept;
                return;
            }
        }
        scenario::Object object = item.object;
        if (spring)
        {
            const auto a = id_of(item.a);
            const auto b = id_of(item.b);
            if (!a || !b)
            {
                ++out_.kept; // what it would hold is not there
                return;
            }
            scenario::values_of(object, "a")[0] = static_cast<Real>(*a);
            scenario::values_of(object, "b")[0] = static_cast<Real>(*b);
        }
        const Id id = run_.new_id();
        made_.emplace(item.item, id);
        (spring ? springs_in_ : in_)
            .emplace_back(scene::Add{{id, item.name, std::move(object), {recipe_, item.item}}});
        ++out_.added;
    }

    // Sets what the nodes give otherwise than they did.
    void mend(const Item& item)
    {
        const auto live = live_.find(item.item);
        const Item* const was = gave(item.item);
        if (was == nullptr || live == live_.end() || gone_.contains(live->second.id))
        {
            return;
        }
        const scene::Thing& thing = live->second;
        const bool sure = !known_.unsure.contains(item.item);
        std::optional<std::pair<Id, Id>> ends; // where a spring goes that is joined anew
        if (item.object.kind == ObjectKind::Spring)
        {
            const std::pair<Id, Id> is = ends_of(thing.object);
            const auto to = ends_for(item, *was, thing, sure);
            if (!to)
            {
                gone_.insert(thing.id); // it has nothing to hold any more
                return;
            }
            if (*to != is)
            {
                ends = to;
            }
        }
        std::vector<scene::Change> sets;
        if (!sure)
        {
            ++out_.unsure;
        }
        else
        {
            set_values(item, *was, thing, sets);
        }
        if (ends)
        {
            join(thing, *ends, sets);
        }
        else
        {
            for (scene::Change& set : sets)
            {
                (eases(set, *was) ? easing_ : sets_).push_back(std::move(set));
            }
        }
        out_.changed += ends || !sets.empty() ? 1 : 0;
    }

    void set_values(const Item& item, const Item& was, const scene::Thing& live,
                    std::vector<scene::Change>& sets)
    {
        if (item.name != was.name && !by_hand(live.id, "name"))
        {
            sets.emplace_back(scene::SetName{live.id, item.name});
        }
        const std::vector<FieldValues> then = fields_of(was.object);
        const std::vector<FieldValues> now = fields_of(item.object);
        for (std::size_t i = 0; i < now.size(); ++i)
        {
            const std::string& name = now[i].name;
            const Real from = name == "px" ? places_ : name == "vx" ? speeds_ : Real{0};
            if (same_value(name, now[i].values, then[i].values, from) || by_hand(live.id, name))
            {
                continue;
            }
            // A box with moments of its own may have no sides to set any more.
            if (!scenario::field_of(live.object.kind, name == "turn" ? "axisx" : name))
            {
                ++out_.kept;
                continue;
            }
            sets.emplace_back(scene::Set{live.id, name, now[i].values});
        }
    }

    // Whether a change asks less of a world than what is there now: a heavier bead, and a
    // spring that pulls or brakes less.
    static bool eases(const scene::Change& change, const Item& was)
    {
        const auto* const set = std::get_if<scene::Set>(&change);
        if (set == nullptr)
        {
            return false;
        }
        const auto before = scenario::values_of(was.object, set->field);
        return before.size() == 1 && set->values.size() == 1 &&
               ((set->field == "mass" && set->values[0] > before[0]) ||
                ((set->field == "stiffness" || set->field == "damping") &&
                 set->values[0] < before[0]));
    }

    bool by_hand(Id id, const std::string& field)
    {
        const bool hand = known_.hands.contains({id, field});
        out_.kept += hand ? 1 : 0;
        return hand;
    }

    // What a spring that is there holds after this, or nothing when something of it is not
    // there. An end that a hand moved stays, until what it holds goes: then it is the nodes'
    // again. No spring ever joins a thing to itself.
    std::optional<std::pair<Id, Id>> ends_for(const Item& item, const Item& was,
                                              const scene::Thing& live, bool sure)
    {
        const auto [a, b] = ends_of(live.object);
        const bool turned = item.a == was.b && item.b == was.a; // the same spring
        const std::optional<Id> given[2] = {id_of(turned ? item.b : item.a),
                                            id_of(turned ? item.a : item.b)};
        std::optional<Id> to[2] = {a, b};
        for (const auto& [k, field, now, then] :
             {std::tuple{0, "a", &item.a, &was.a}, std::tuple{1, "b", &item.b, &was.b}})
        {
            const bool other = sure && !turned && *now != *then && !by_hand(live.id, field);
            if (other || gone_.contains(*to[k]))
            {
                to[k] = given[k];
            }
        }
        if (to[0] == to[1] && to[0])
        {
            ++out_.kept;
            const bool there = !gone_.contains(a) && !gone_.contains(b);
            to[0] = there ? std::optional{a} : given[0];
            to[1] = there ? std::optional{b} : given[1];
        }
        return to[0] && to[1] ? std::optional{std::pair{*to[0], *to[1]}} : std::nullopt;
    }

    // Takes a spring out and puts it in between two other things, as it is otherwise and with
    // what the nodes give anew. Moving one end and then the other would hang it between two
    // that nobody meant.
    void join(scene::Thing spring, const std::pair<Id, Id>& ends,
              const std::vector<scene::Change>& sets)
    {
        springs_out_.emplace_back(scene::Remove{spring.id});
        for (const scene::Change& change : sets)
        {
            if (const auto* const set = std::get_if<scene::Set>(&change))
            {
                std::ranges::copy(set->values,
                                  scenario::values_of(spring.object, set->field).begin());
            }
            else if (const auto* const name = std::get_if<scene::SetName>(&change))
            {
                spring.name = name->name;
            }
        }
        scenario::values_of(spring.object, "a")[0] = static_cast<Real>(ends.first);
        scenario::values_of(spring.object, "b")[0] = static_cast<Real>(ends.second);
        spring.id = run_.new_id();
        springs_in_.emplace_back(scene::Add{std::move(spring)});
    }

    void take_out()
    {
        std::set<Id> springs;
        for (const auto& [item, live] : live_)
        {
            if (!gone_.contains(live.id))
            {
                continue;
            }
            // With the springs that hold it, whoever put them there. Those of these nodes that
            // stay have been joined to something else by then.
            for (const scene::Change& change : run_.worlds().removal(live.id))
            {
                const Id each = scene::subject(change);
                const scene::Origin origin = run_.origin(each);
                if (each == live.id && live.object.kind != ObjectKind::Spring)
                {
                    out_of_it_.emplace_back(scene::Remove{each});
                    ++out_.removed;
                }
                else if (each == live.id || origin.recipe != recipe_)
                {
                    springs.insert(each);
                }
            }
        }
        for (const Id id : springs)
        {
            springs_out_.emplace_back(scene::Remove{id});
            ++out_.removed;
        }
    }

    scene::Timeline& run_;
    Id recipe_;
    Known known_;
    std::unordered_map<std::string, const Item*> new_;
    std::map<std::string, scene::Thing> live_; // in an order that is always the same
    std::unordered_map<std::string, Id> made_;
    std::set<Id> gone_;
    Real places_{0.0}; // the largest of each, for what is a last digit
    Real speeds_{0.0};

    std::vector<scene::Change> springs_out_;
    std::vector<scene::Change> easing_;
    std::vector<scene::Change> in_;
    std::vector<scene::Change> sets_;
    std::vector<scene::Change> springs_in_;
    std::vector<scene::Change> out_of_it_;
    Rebuilt out_;
};

Rebuilt failed(std::string error, std::string at = {})
{
    Rebuilt out;
    out.error = std::move(error);
    out.error_at = std::move(at);
    return out;
}
} // namespace

Rebuilt build_again(scene::Timeline& run, Id recipe, const Scripts& scripts, const Limits& limits)
{
    const scene::Recipe* const found = run.recipe(recipe);
    if (found == nullptr || found->kind != "nodes")
    {
        return failed("There are no such nodes in this scene.");
    }
    Document now;
    if (std::string bad = read_document(found->text, now, limits); !bad.empty())
    {
        return failed("The nodes cannot be read. " + bad);
    }
    const scene::Scene scene = run.now();
    const Built after = build(now, scene, scripts, limits);
    if (!after.ok())
    {
        return failed(after.error, after.error_at);
    }
    std::string text = found->text;
    Rebuilt out =
        Rebuild{run, recipe, Reading{run, recipe}.read(scripts, limits), after}.make(after);
    out.changes.emplace_back(scene::Build{recipe, std::move(text)});
    return out;
}

BuiltInto build_into(scene::Timeline& run, Id recipe, const Scripts& scripts,
                     const Limits& limits)
{
    BuiltInto out;
    out.rebuilt = build_again(run, recipe, scripts, limits);
    if (out.rebuilt.ok())
    {
        out.problems = run.change(out.rebuilt.changes);
    }
    return out;
}
} // namespace malloy::nodes
