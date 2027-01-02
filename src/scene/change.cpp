#include <malloy/scene/change.hpp>

namespace malloy::scene
{
namespace
{
bool same(const math::Vec3& a, const math::Vec3& b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}
} // namespace

bool Push::operator==(const Push& other) const
{
    return id == other.id && same(impulse, other.impulse) &&
           at.has_value() == other.at.has_value() && (!at || same(*at, *other.at));
}

Id subject(const Change& change)
{
    return std::visit(
        [](const auto& c) -> Id {
            if constexpr (requires { c.thing; })
            {
                return c.thing.id;
            }
            else if constexpr (requires { c.id; })
            {
                return c.id;
            }
            else if constexpr (requires { c.recipe; })
            {
                return c.recipe;
            }
            else
            {
                return c.science;
            }
        },
        change);
}

bool same_target(const Change& a, const Change& b)
{
    if (a.index() != b.index())
    {
        return false;
    }
    if (const Set* const set = std::get_if<Set>(&a))
    {
        return set->id == std::get<Set>(b).id && set->field == std::get<Set>(b).field;
    }
    if (const SetSetting* const set = std::get_if<SetSetting>(&a))
    {
        return set->science == std::get<SetSetting>(b).science &&
               set->name == std::get<SetSetting>(b).name;
    }
    if (const Build* const build = std::get_if<Build>(&a))
    {
        return build->recipe == std::get<Build>(b).recipe;
    }
    const SetName* const named = std::get_if<SetName>(&a);
    return named != nullptr && named->id == std::get<SetName>(b).id;
}
} // namespace malloy::scene
