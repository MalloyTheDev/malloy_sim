#include <malloy/script/script.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>
#include <numbers>
#include <random>
#include <set>
#include <type_traits>
#include <utility>

#include <malloy/math/math.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/settings.hpp>

// Compiled as C++ (lua_unit.cpp), so without lua.hpp, which would say extern "C".
#include <lua.h>
#include <lauxlib.h>
#include <lualib.h>

namespace malloy::script
{
namespace
{
using math::Real;
using math::Vec3;
using scenario::Object;
using scenario::ObjectKind;
using scenario::ScenarioType;

// --- The words of a script ---

// What is done with the numbers a person writes, on the way to an object's values.
enum class As
{
    Is,      // as they are
    Halved,  // a whole width, and the object keeps half
    Degrees, // and the object keeps radians
    Joined,  // an object made before, and the spring keeps its place
};

enum class Left // when it is left out
{
    Refused,
    Zero,
    One,
    UpZ,     // the axis z
    Between, // a spring is as long as its ends are apart
};

struct Word
{
    const char* name;
    As as{As::Is};
    Left left{Left::Refused};
};

// What makes an object, with one word for each of scenario::fields(kind), in their order.
struct Maker
{
    const char* name;
    ScenarioType science;
    ObjectKind kind;
    std::vector<Word> words;
    const char* example{"mass = 1"}; // what an error shows it with
};

const std::vector<Maker>& makers()
{
    static const Word mass{"mass"};
    static const Word at{"at", As::Is, Left::Zero};
    static const Word velocity{"velocity", As::Is, Left::Zero};
    static const Word axis{"axis", As::Is, Left::UpZ};
    static const Word angle{"angle", As::Degrees, Left::Zero};
    static const Word spin{"spin", As::Is, Left::Zero};
    static const std::vector<Maker> all{
        {"body", ScenarioType::NBody3D, ObjectKind::Body3, {mass, at, velocity}},
        {"particle", ScenarioType::Particles3D, ObjectKind::Particle3,
         {mass, {"radius"}, at, velocity}},
        {"box", ScenarioType::Rigid3D, ObjectKind::Box3,
         {mass, {"size", As::Halved}, at, axis, angle, velocity, spin}},
        {"ball", ScenarioType::Rigid3D, ObjectKind::Sphere3,
         {mass, {"radius"}, at, axis, angle, velocity, spin}},
        {"body", ScenarioType::Rigid3D, ObjectKind::RigidBody3,
         {mass, {"inertia"}, {"radius", As::Is, Left::Zero}, at, axis, angle, velocity, spin}},
        {"plane", ScenarioType::Rigid3D, ObjectKind::Plane3,
         {{"normal"}, {"offset", As::Is, Left::Zero}},
         "normal = {0, 0, 1}"},
        {"bead", ScenarioType::Springs3D, ObjectKind::SpringNode3, {mass, at, velocity}},
        {"spring", ScenarioType::Springs3D, ObjectKind::Spring,
         {{"a", As::Joined}, {"b", As::Joined}, {"length", As::Is, Left::Between}, {"stiffness"},
          {"damping", As::Is, Left::Zero}},
         "a = first, b = second"},
        {"charge", ScenarioType::Charges3D, ObjectKind::Charge3,
         {mass, {"charge"}, at, velocity}},
        {"car", ScenarioType::Cars, ObjectKind::Car,
         {mass, {"turning_mass", As::Is, Left::Zero}, {"drag_constant", As::Is, Left::Zero},
          {"drag_linear", As::Is, Left::Zero}, {"drag_square", As::Is, Left::Zero},
          {"drive_force", As::Is, Left::Zero}, {"power", As::Is, Left::Zero},
          {"speed_limit", As::Is, Left::Zero}, {"grip", As::Is, Left::One},
          {"throttle", As::Is, Left::Zero}, {"brake", As::Is, Left::Zero}, at, velocity}},
        {"stretch", ScenarioType::Cars, ObjectKind::Stretch,
         {{"length"}, {"grade", As::Is, Left::Zero}},
         "length = 10"}};
    return all;
}

// --- One run of a script ---

struct Run
{
    const scene::Scene& scene;
    std::span<const Chosen> chosen;
    Limits limits;
    Result result{};

    std::set<std::string> names{}; // of the objects so far
    std::uint64_t instructions{0};
    std::size_t memory{0};
    bool text_refused{false}; // the last refusal of the allocator was of one long text
    bool out_of_time{false};  // the allocator has refused for the time
    bool stopping{false};     // an error about the time is being made, which takes memory
    int last_line{0};
    std::chrono::steady_clock::time_point started{std::chrono::steady_clock::now()};
};

Run& run_of(lua_State* state) { return **static_cast<Run**>(lua_getextraspace(state)); }

// The name that the handle of an object, and the stream of random numbers, go by in Lua.
constexpr const char* object_type = "object";
constexpr const char* random_type = "random";
constexpr const char* handles = "handles"; // the handles by the places of their objects

// Stops the script with the line it is at. Everything on the way out is destroyed, since
// an error in Lua is an exception here.
[[noreturn]] void fail(lua_State* state, const std::string& message)
{
    luaL_where(state, 1);
    lua_pushlstring(state, message.data(), message.size());
    lua_concat(state, 2);
    lua_error(state);
    std::abort(); // lua_error() does not return
}

bool late(const Run& run)
{
    if (run.limits.stop != nullptr && run.limits.stop->load(std::memory_order_relaxed))
    {
        return true;
    }
    const std::chrono::duration<double> taken = std::chrono::steady_clock::now() - run.started;
    return taken.count() > run.limits.seconds;
}

constexpr const char* too_late = "the script takes too long";

// Gives Lua its memory, up to the limit and until the time is over: near the limit each new
// piece can set off a search through all there is for what can go. Asking for less is never
// refused: Lua 5.5.1 counts on that.
void* allocate(void* user, void* block, std::size_t old_size, std::size_t size)
{
    Run& run = *static_cast<Run*>(user);
    const std::size_t kind = block == nullptr ? old_size : 0; // what is being made
    const std::size_t had = block == nullptr ? 0 : old_size;
    if (size == 0)
    {
        std::free(block);
        run.memory -= had;
        return nullptr;
    }
    if (size > had)
    {
        if (!run.stopping && (run.out_of_time || late(run)))
        {
            run.out_of_time = true;
            return nullptr;
        }
        const bool long_text = kind == LUA_TSTRING && size > run.limits.text;
        if (long_text || size - had > run.limits.memory - std::min(run.memory, run.limits.memory))
        {
            run.text_refused = long_text;
            return nullptr;
        }
    }
    void* const moved = std::realloc(block, size);
    if (moved == nullptr)
    {
        return size <= had ? block : nullptr;
    }
    run.memory += size;
    run.memory -= had;
    return moved;
}

constexpr int counted_at_once = 100;

// Called by Lua after every so many instructions.
void look_in(lua_State* state, lua_Debug* at)
{
    Run& run = run_of(state);
    run.instructions += counted_at_once;
    lua_getinfo(state, "l", at);
    run.last_line = at->currentline;
    const bool too_many = run.instructions > run.limits.instructions;
    if (too_many || late(run))
    {
        run.stopping = true;
        luaL_where(state, 0); // the hooked function itself
        lua_pushstring(state, too_many
                                  ? "the script does not come to an end. Is there a loop that "
                                    "never stops?"
                                  : too_late);
        lua_concat(state, 2);
        lua_error(state);
    }
}

// --- Text ---

// A line that can be shown anywhere: what controls a terminal is a space.
std::string shown(std::string_view text)
{
    std::string out{text};
    std::replace_if(
        out.begin(), out.end(),
        [](char c) { return static_cast<unsigned char>(c) < 0x20 || c == 0x7F; }, ' ');
    return out;
}

// A word as an error repeats it.
std::string in_quotes(std::string_view word)
{
    return '\'' + shown(word.substr(0, 40)) + (word.size() > 40 ? "...'" : "'");
}

const char* type_word(lua_State* state, int index)
{
    return lua_type(state, index) == LUA_TUSERDATA ? "object" : luaL_typename(state, index);
}

// A value as text, with no address in it. Numbers are as Lua writes them, 5.0 included, so
// that tostring() and .. say the same.
std::string text_of(lua_State* state, int index)
{
    switch (lua_type(state, index))
    {
    case LUA_TBOOLEAN:
        return lua_toboolean(state, index) != 0 ? "true" : "false";
    case LUA_TNUMBER:
    {
        const double value = lua_tonumber(state, index);
        if (!std::isfinite(value)) // which each system writes in its own way
        {
            return std::isnan(value) ? "nan" : value > 0.0 ? "inf" : "-inf";
        }
        lua_pushvalue(state, index); // turned into text in place, and the value stays
        std::string out = lua_tostring(state, -1);
        lua_pop(state, 1);
        return out;
    }
    case LUA_TSTRING:
    {
        std::size_t size = 0;
        const char* const text = lua_tolstring(state, index, &size);
        return {text, size};
    }
    default:
        return type_word(state, index);
    }
}

// The word nearest to one that is not there, when it is two slips away at most.
std::string near_word(std::string_view typed, const std::vector<std::string>& words)
{
    std::string best;
    std::size_t least = 3;
    for (const std::string& word : words)
    {
        std::vector<std::size_t> row(word.size() + 1);
        for (std::size_t j = 0; j < row.size(); ++j)
        {
            row[j] = j;
        }
        for (std::size_t i = 1; i <= std::min(typed.size(), std::size_t{32}); ++i)
        {
            std::size_t diagonal = std::exchange(row[0], i);
            for (std::size_t j = 1; j < row.size(); ++j)
            {
                const std::size_t changed = diagonal + (typed[i - 1] == word[j - 1] ? 0 : 1);
                diagonal =
                    std::exchange(row[j], std::min({row[j] + 1, row[j - 1] + 1, changed}));
            }
        }
        if (row.back() < least && row.back() < word.size())
        {
            least = row.back();
            best = word;
        }
    }
    return best;
}

// "there is no 'sise', did you mean 'size'?"
std::string not_there(std::string_view typed, const std::vector<std::string>& words)
{
    const std::string near = near_word(typed, words);
    std::string out = "there is no " + in_quotes(typed);
    if (!near.empty())
    {
        return out + ", did you mean '" + near + "'?";
    }
    for (const std::string& word : words)
    {
        out += (&word == &words.front() ? ". There is " : ", ") + word;
    }
    return out;
}

// --- Reading numbers ---

double number_at(lua_State* state, int index, const std::string& what)
{
    if (lua_type(state, index) != LUA_TNUMBER)
    {
        fail(state, what + " must be a number, not " + type_word(state, index));
    }
    const double value = lua_tonumber(state, index);
    if (!std::isfinite(value))
    {
        fail(state, what + " is " + text_of(state, index) + ", which is not a number to use");
    }
    return value;
}

// As many numbers as a value has: one, or a list such as {0, 0, 1}.
std::vector<Real> numbers_at(lua_State* state, int index, std::size_t count,
                             const std::string& what)
{
    if (count == 1)
    {
        return {number_at(state, index, what)};
    }
    const int list = lua_absindex(state, index);
    if (lua_type(state, list) != LUA_TTABLE || lua_rawlen(state, list) != count)
    {
        fail(state, what + " must be " + std::to_string(count) + " numbers, as in {0, 0, 1}");
    }
    std::vector<Real> out;
    for (std::size_t i = 1; i <= count; ++i)
    {
        lua_rawgeti(state, list, static_cast<lua_Integer>(i));
        out.push_back(number_at(state, -1, what));
        lua_pop(state, 1);
    }
    return out;
}

// --- Lists ---

// More than a script needs, and little enough that one call to go through it is short.
constexpr std::size_t longest_list = 1'000'000;

// For what works through a list in one instruction, where the count does not see it.
void check_time(lua_State* state)
{
    if (late(run_of(state)))
    {
        run_of(state).stopping = true;
        fail(state, too_late);
    }
}

// A key of a table that is the same in every run: text, a number, true or false.
struct Key
{
    int type{LUA_TNIL};
    double number{0.0};
    lua_Integer whole{0};
    bool is_whole{false};
    std::string_view text{}; // kept alive by the table
};

bool comes_before(const Key& a, const Key& b)
{
    if (a.type != b.type)
    {
        return a.type < b.type;
    }
    return a.type == LUA_TSTRING ? a.text < b.text
           : a.number != b.number ? a.number < b.number
                                  : a.whole < b.whole;
}

// The keys of a table in an order of their own: numbers from the smallest up, then text by
// its letters. The order of the table itself can depend on addresses, also of keys that
// are gone. Refused when a key is an object or a table, which has no order.
std::vector<Key> keys_of(lua_State* state, int index, const std::string& what)
{
    check_time(state);
    const int table = lua_absindex(state, index);
    std::vector<Key> out;
    for (lua_pushnil(state); lua_next(state, table) != 0; lua_pop(state, 1))
    {
        Key key;
        key.type = lua_type(state, -2);
        switch (key.type)
        {
        case LUA_TSTRING:
        {
            std::size_t size = 0;
            const char* const text = lua_tolstring(state, -2, &size);
            key.text = {text, size};
            break;
        }
        case LUA_TNUMBER:
            key.number = lua_tonumber(state, -2);
            key.is_whole = lua_isinteger(state, -2) != 0;
            key.whole = key.is_whole ? lua_tointeger(state, -2) : 0;
            break;
        case LUA_TBOOLEAN:
            key.whole = lua_toboolean(state, -2);
            break;
        default:
            fail(state, what + "a key is a " + type_word(state, -2) +
                            ", and those come in another order every time");
        }
        if (out.size() == longest_list)
        {
            fail(state, what + "a table with more than a million values is too long");
        }
        out.push_back(key);
    }
    std::sort(out.begin(), out.end(), comes_before);
    return out;
}

// How long a list is, when it is one that can be gone through. Lua's own # of a list with
// holes can be any number.
lua_Integer length_of(lua_State* state, const char* what)
{
    check_time(state);
    if (lua_type(state, 1) != LUA_TTABLE)
    {
        fail(state, std::string{what} + ": the first value must be a list, not " +
                        type_word(state, 1));
    }
    const auto length = lua_rawlen(state, 1);
    if (length > longest_list)
    {
        fail(state, std::string{what} + ": a list with more than a million values is too long");
    }
    return static_cast<lua_Integer>(length);
}

// A place in a list, which must be from 1 to `last`.
lua_Integer place_at(lua_State* state, int index, lua_Integer last, const std::string& what)
{
    int whole = 0; // 2.0 is as good as 2, and "2" is text
    const lua_Integer place =
        lua_type(state, index) == LUA_TNUMBER ? lua_tointegerx(state, index, &whole) : 0;
    if (whole == 0 || place < 1 || place > last)
    {
        fail(state, what + ": the place must be a whole number from 1 to " + std::to_string(last));
    }
    return place;
}

int insert(lua_State* state) // insert(list, value) or insert(list, place, value)
{
    const lua_Integer length = length_of(state, "insert");
    const int given = lua_gettop(state);
    if (given != 2 && given != 3)
    {
        fail(state, "insert: it takes a list and a value, or a list, a place and a value");
    }
    const lua_Integer place =
        given == 2 ? length + 1 : place_at(state, 2, length + 1, "insert");
    for (lua_Integer i = length; i >= place; --i)
    {
        lua_rawgeti(state, 1, i);
        lua_rawseti(state, 1, i + 1);
    }
    lua_rawseti(state, 1, place); // the value is the last thing that was given
    return 0;
}

int remove(lua_State* state) // remove(list) or remove(list, place)
{
    const lua_Integer length = length_of(state, "remove");
    if (length == 0)
    {
        lua_pushnil(state);
        return 1;
    }
    const lua_Integer place =
        lua_isnoneornil(state, 2) ? length : place_at(state, 2, length, "remove");
    lua_rawgeti(state, 1, place);
    for (lua_Integer i = place; i < length; ++i)
    {
        lua_rawgeti(state, 1, i + 1);
        lua_rawseti(state, 1, i);
    }
    lua_pushnil(state);
    lua_rawseti(state, 1, length);
    return 1;
}

int unpack(lua_State* state)
{
    const lua_Integer length = length_of(state, "unpack");
    if (lua_gettop(state) > 1)
    {
        fail(state, "unpack: it takes a list and nothing else");
    }
    constexpr lua_Integer most = 200;
    if (length > most)
    {
        fail(state, "unpack: at most " + std::to_string(most) + " values");
    }
    luaL_checkstack(state, static_cast<int>(most), nullptr);
    for (lua_Integer i = 1; i <= length; ++i)
    {
        lua_rawgeti(state, 1, i);
    }
    return static_cast<int>(length);
}

std::string too_much_text(const Run& run)
{
    return "a piece of text is longer than " + std::to_string(run.limits.text / 1024) + " KB";
}

int concat(lua_State* state) // concat(list, between)
{
    const lua_Integer length = length_of(state, "concat");
    const int between_type = lua_type(state, 2);
    if (lua_gettop(state) > 2 || (between_type != LUA_TNONE && between_type != LUA_TNIL &&
                                  between_type != LUA_TSTRING && between_type != LUA_TNUMBER))
    {
        fail(state, "concat: it takes a list and the text to put between its values");
    }
    const std::string between = lua_isnoneornil(state, 2) ? std::string{} : text_of(state, 2);
    std::string out;
    for (lua_Integer i = 1; i <= length; ++i)
    {
        const int type = lua_rawgeti(state, 1, i);
        if (type != LUA_TSTRING && type != LUA_TNUMBER)
        {
            fail(state, "concat: value " + std::to_string(i) + " is a " + type_word(state, -1));
        }
        out += (i > 1 ? between : std::string{}) + text_of(state, -1);
        lua_pop(state, 1);
        if (out.size() > run_of(state).limits.text)
        {
            fail(state, too_much_text(run_of(state)));
        }
    }
    lua_pushlstring(state, out.data(), out.size());
    return 1;
}

// --- Objects ---

// The place in the list of made objects, from 1, that a handle stands for, or 0.
std::size_t place_of(lua_State* state, int index)
{
    const void* const handle = luaL_testudata(state, index, object_type);
    return handle == nullptr ? 0 : *static_cast<const std::size_t*>(handle);
}

const Maker& maker_of(const Object& object)
{
    return *std::find_if(makers().begin(), makers().end(),
                         [&](const Maker& m) { return m.kind == object.kind; });
}

// The numbers of one word of an object, as the object keeps them.
std::span<const Real> values_of(const Object& object, std::size_t word)
{
    const std::span<const scenario::Field> fields = scenario::fields(object.kind);
    std::size_t first = 0;
    for (std::size_t i = 0; i < word; ++i)
    {
        first += fields[i].count;
    }
    return std::span{object.values}.subspan(first, fields[word].count);
}

constexpr Real one_degree = std::numbers::pi_v<Real> / Real{180};

// Refuses what is not a word of this object.
void only_words(lua_State* state, const Maker& maker)
{
    std::vector<std::string> words{"name"};
    for (const Word& word : maker.words)
    {
        words.emplace_back(word.name);
    }
    const std::string what = std::string{maker.name} + ": ";
    for (const Key& key : keys_of(state, 1, what))
    {
        if (key.type != LUA_TSTRING)
        {
            fail(state, what + "every value needs its word, as in " + maker.example);
        }
        if (std::find(words.begin(), words.end(), key.text) == words.end())
        {
            fail(state, what + not_there(key.text, words));
        }
    }
}

// How far apart the two ends of a spring are.
Real apart(lua_State* state, const Run& run, const Object& spring)
{
    const auto position = [&](Real place) {
        const Object& bead = run.result.made[static_cast<std::size_t>(place) - 1].object;
        const std::span<const Real> at = values_of(bead, 1);
        return Vec3{at[0], at[1], at[2]};
    };
    const Real length = math::length(position(spring.values[1]) - position(spring.values[0]));
    if (!(length > Real{0}) || !std::isfinite(length))
    {
        fail(state, "spring: its ends are in one place, so it needs a length");
    }
    return length;
}

// What an object takes for one word, from the table on the stack.
std::vector<Real> read_word(lua_State* state, const Maker& maker, std::size_t index,
                            const Object& so_far)
{
    const Run& run = run_of(state);
    const Word& word = maker.words[index];
    const std::size_t count = scenario::fields(maker.kind)[index].count;
    const std::string what = std::string{maker.name} + ": " + word.name;
    lua_getfield(state, 1, word.name);
    std::vector<Real> out(count, Real{0});
    if (lua_isnil(state, -1))
    {
        switch (word.left)
        {
        case Left::Refused:
            fail(state, what + " is missing");
        case Left::Between:
            out[0] = apart(state, run, so_far);
            break;
        case Left::UpZ:
            out[2] = Real{1};
            break;
        case Left::One:
            out[0] = Real{1};
            break;
        case Left::Zero:
            break;
        }
    }
    else if (word.as == As::Joined)
    {
        const std::size_t place = place_of(state, -1);
        if (place == 0 || run.result.made[place - 1].object.kind != ObjectKind::SpringNode3)
        {
            fail(state, what + " must be a bead: keep what bead{...} gives, as in local b = "
                               "bead{...}");
        }
        out[0] = static_cast<Real>(place);
    }
    else
    {
        out = numbers_at(state, -1, count, what);
        if (word.left == Left::UpZ && out[0] == 0.0 && out[1] == 0.0 && out[2] == 0.0)
        {
            fail(state, what + " is {0, 0, 0}, which is no direction");
        }
        for (Real& value : out)
        {
            value *= word.as == As::Halved    ? Real{0.5}
                     : word.as == As::Degrees ? one_degree
                                              : Real{1};
        }
    }
    lua_pop(state, 1);
    return out;
}

std::string read_name(lua_State* state, const Maker& maker)
{
    Run& run = run_of(state);
    lua_getfield(state, 1, "name");
    std::string name;
    if (!lua_isnil(state, -1))
    {
        if (lua_type(state, -1) != LUA_TSTRING)
        {
            fail(state, std::string{maker.name} + ": name must be text in quotes");
        }
        name = text_of(state, -1);
        if (const std::string wrong = scene::name_error(name); !wrong.empty())
        {
            fail(state, std::string{maker.name} + ": " + wrong);
        }
        if (!name.empty() && !run.names.insert(name).second)
        {
            fail(state, std::string{maker.name} + ": there is already one named " +
                            in_quotes(name) +
                            ". In a loop, name = \"box \" .. i gives each its own");
        }
    }
    lua_pop(state, 1);
    return name;
}

int line_here(lua_State* state)
{
    lua_Debug at{};
    if (lua_getstack(state, 1, &at) == 0)
    {
        return 0;
    }
    lua_getinfo(state, "l", &at);
    return std::max(at.currentline, 0);
}

// An object has one handle, so that spring.a == first, also as the key of a table.
void push_object(lua_State* state, std::size_t place)
{
    lua_getfield(state, LUA_REGISTRYINDEX, handles);
    if (lua_rawgeti(state, -1, static_cast<lua_Integer>(place)) == LUA_TNIL)
    {
        lua_pop(state, 1);
        void* const handle = lua_newuserdatauv(state, sizeof(std::size_t), 0);
        new (handle) std::size_t{place};
        luaL_setmetatable(state, object_type);
        lua_pushvalue(state, -1);
        lua_rawseti(state, -3, static_cast<lua_Integer>(place));
    }
    lua_remove(state, -2);
}

// box{...} and the others. The first upvalue is the name that was called.
int make_object(lua_State* state)
{
    const std::string called = text_of(state, lua_upvalueindex(1));
    Run& run = run_of(state);
    const ScenarioType science = run.scene.science.settings.type;
    const auto maker = std::find_if(makers().begin(), makers().end(), [&](const Maker& m) {
        return called == m.name && m.science == science;
    });
    if (maker == makers().end())
    {
        std::string there;
        for (const Maker& m : makers())
        {
            there += m.science != science ? "" : (there.empty() ? "" : ", ") + std::string{m.name};
        }
        fail(state, "this scene has no science for a " + called + ". It takes: " + there);
    }
    if (lua_gettop(state) != 1 || lua_type(state, 1) != LUA_TTABLE)
    {
        fail(state,
             called + ": its values go in braces, as in " + called + '{' + maker->example + '}');
    }
    if (run.result.made.size() >= run.limits.objects)
    {
        fail(state, "a script can make at most " + std::to_string(run.limits.objects) +
                        " objects");
    }
    only_words(state, *maker);
    Made made;
    made.object.kind = maker->kind;
    for (std::size_t i = 0; i < maker->words.size(); ++i)
    {
        const std::vector<Real> values = read_word(state, *maker, i, made.object);
        made.object.values.insert(made.object.values.end(), values.begin(), values.end());
    }
    made.name = read_name(state, *maker);
    made.line = static_cast<std::size_t>(line_here(state));

    run.result.made.push_back(std::move(made));
    push_object(state, run.result.made.size());
    return 1;
}

void push_numbers(lua_State* state, std::span<const Real> values)
{
    lua_createtable(state, static_cast<int>(values.size()), 0);
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        lua_pushnumber(state, values[i]);
        lua_rawseti(state, -2, static_cast<lua_Integer>(i) + 1);
    }
}

// b.at, b.mass: what an object was given.
int read_object(lua_State* state)
{
    const Run& run = run_of(state);
    const std::size_t place = place_of(state, 1);
    if (place == 0)
    {
        fail(state, "this is no object");
    }
    const Made& made = run.result.made[place - 1];
    const Maker& maker = maker_of(made.object);
    const std::string typed = text_of(state, 2);
    std::vector<std::string> words{"name"};
    if (typed == "name")
    {
        lua_pushlstring(state, made.name.data(), made.name.size());
        return 1;
    }
    for (std::size_t i = 0; i < maker.words.size(); ++i)
    {
        const Word& word = maker.words[i];
        words.emplace_back(word.name);
        if (typed != word.name)
        {
            continue;
        }
        const std::span<const Real> kept = values_of(made.object, i);
        std::vector<Real> values(kept.begin(), kept.end());
        if (word.as == As::Joined)
        {
            push_object(state, static_cast<std::size_t>(values[0]));
            return 1;
        }
        for (Real& value : values)
        {
            value = word.as == As::Halved    ? value * Real{2}
                    : word.as == As::Degrees ? value / one_degree
                                             : value;
        }
        if (values.size() == 1)
        {
            lua_pushnumber(state, values[0]);
        }
        else
        {
            push_numbers(state, values);
        }
        return 1;
    }
    fail(state, std::string{maker.name} + ": " + not_there(typed, words));
}

int write_object(lua_State* state)
{
    fail(state, "an object is made with all its values in the braces, and not changed after");
}

// --- The scene ---

// `scene`: what the script is for. Its first upvalue is the table with the values.
int read_scene(lua_State* state)
{
    lua_pushvalue(state, 2);
    const int type = lua_rawget(state, lua_upvalueindex(1));
    if (type == LUA_TTABLE) // a copy, as what a script does with it changes nothing
    {
        lua_createtable(state, 3, 0);
        for (lua_pushnil(state); lua_next(state, -3) != 0; lua_pop(state, 1))
        {
            lua_pushvalue(state, -2);
            lua_pushvalue(state, -2);
            lua_rawset(state, -5);
        }
    }
    if (type != LUA_TNIL)
    {
        return 1;
    }
    std::vector<std::string> words;
    for (lua_pushnil(state); lua_next(state, lua_upvalueindex(1)) != 0; lua_pop(state, 1))
    {
        words.push_back(text_of(state, -2));
    }
    std::sort(words.begin(), words.end());
    fail(state, "scene: " + not_there(text_of(state, 2), words));
}

int write_scene(lua_State* state)
{
    fail(state, "a script cannot change the scene, only add to it. Its settings are in the "
                "scene itself");
}

// A table that answers with one function and refuses to be written to.
void push_guard(lua_State* state, lua_CFunction read, lua_CFunction write) // pops the upvalue
{
    lua_createtable(state, 0, 2);
    lua_insert(state, -2);
    lua_pushcclosure(state, read, 1);
    lua_setfield(state, -2, "__index");
    lua_pushcfunction(state, write);
    lua_setfield(state, -2, "__newindex");
    lua_createtable(state, 0, 0);
    lua_insert(state, -2);
    lua_setmetatable(state, -2);
}

void push_scene(lua_State* state, const scene::Scene& scene)
{
    lua_createtable(state, 0, 8);
    lua_pushstring(state, scenario::type_name(scene.science.settings.type));
    lua_setfield(state, -2, "science");
    lua_pushstring(state, scene.units == scene::Units::SI ? "SI" : "none");
    lua_setfield(state, -2, "units");
    for (const scenario::Setting& row : scenario::settings(scene.science.settings))
    {
        if (row.kind != scenario::SettingKind::Real)
        {
            continue; // the length of a run and its seed are no business of a script
        }
        std::vector<Real> values;
        for (const scenario::SettingValue& value : row.values)
        {
            Real number{};
            std::from_chars(value.text.data(), value.text.data() + value.text.size(), number);
            values.push_back(number);
        }
        if (values.size() == 1)
        {
            lua_pushnumber(state, values[0]);
        }
        else
        {
            push_numbers(state, values);
            for (std::size_t i = 0; i < values.size(); ++i)
            {
                if (const std::string axis = row.values[i].axis; axis.size() > 1)
                {
                    lua_pushnumber(state, values[i]); // bounds.min_x, beside its number
                    lua_setfield(state, -2, axis.c_str());
                }
            }
        }
        lua_setfield(state, -2, row.name.c_str());
    }
    push_guard(state, read_scene, write_scene);
}

// --- Parameters and random numbers ---

int param(lua_State* state) // param("Boxes", 12, 3, 30)
{
    Run& run = run_of(state);
    if (lua_type(state, 1) != LUA_TSTRING || lua_rawlen(state, 1) == 0)
    {
        fail(state, "param: its name comes first, as in param(\"Boxes\", 12, 3, 30)");
    }
    Parameter out;
    out.name = text_of(state, 1);
    if (const std::string wrong = scene::name_error(out.name); !wrong.empty())
    {
        fail(state, "param: " + wrong);
    }
    for (const Parameter& other : run.result.parameters)
    {
        if (other.name == out.name)
        {
            fail(state, "param: there is already one named " + in_quotes(out.name));
        }
    }
    if (run.result.parameters.size() == 100)
    {
        fail(state, "param: a script can have at most 100");
    }
    out.start = number_at(state, 2, "param: the value it starts with");
    out.whole = lua_isinteger(state, 2) != 0;
    const auto limit = [&](int index, const char* what) -> std::optional<double> {
        if (lua_isnoneornil(state, index))
        {
            return std::nullopt;
        }
        out.whole = out.whole && lua_isinteger(state, index) != 0;
        return number_at(state, index, what);
    };
    out.low = limit(3, "param: the smallest value");
    out.high = limit(4, "param: the largest value");
    const double low = out.low.value_or(-std::numeric_limits<double>::max());
    const double high = out.high.value_or(std::numeric_limits<double>::max());
    if (!(low <= out.start && out.start <= high))
    {
        fail(state, "param: " + in_quotes(out.name) + " starts outside its own range");
    }
    out.value = out.start;
    for (const Chosen& chosen : run.chosen)
    {
        if (chosen.name == out.name && std::isfinite(chosen.value))
        {
            const double value = out.whole ? std::round(chosen.value) : chosen.value;
            out.value = std::clamp(value, low, high);
        }
    }
    constexpr double largest_whole = 9007199254740992.0; // 2^53
    if (out.whole && std::abs(out.value) <= largest_whole)
    {
        lua_pushinteger(state, static_cast<lua_Integer>(out.value));
    }
    else
    {
        lua_pushnumber(state, out.value);
    }
    run.result.parameters.push_back(std::move(out));
    return 1;
}

using Stream = std::mt19937_64;
static_assert(std::is_trivially_destructible_v<Stream>); // Lua frees it without a word

int make_random(lua_State* state) // local r = random(7)
{
    if (lua_isinteger(state, 1) == 0)
    {
        fail(state, "random: it needs a whole number to start from, as in local r = random(7). "
                    "The same number gives the same values every time");
    }
    const auto seed = static_cast<std::uint64_t>(lua_tointeger(state, 1));
    void* const stream = lua_newuserdatauv(state, sizeof(Stream), 0);
    new (stream) Stream{seed};
    luaL_setmetatable(state, random_type);
    return 1;
}

int next_random(lua_State* state) // r() from 0 to 1, or r(low, high)
{
    auto& stream = *static_cast<Stream*>(luaL_checkudata(state, 1, random_type));
    const bool between = lua_gettop(state) > 1;
    const double low = between ? number_at(state, 2, "random: the smallest value") : 0.0;
    const double high = between ? number_at(state, 3, "random: the largest value") : 1.0;
    if (!std::isfinite(high - low))
    {
        fail(state, "random: the two values are too far apart");
    }
    const double share = static_cast<double>(stream() >> 11U) * 0x1p-53; // below 1
    lua_pushnumber(state, low + (high - low) * share);
    return 1;
}

// --- Plain words of the language, without what could hang, vary or reach outside ---

int print(lua_State* state)
{
    constexpr std::size_t most_lines = 200;
    constexpr std::size_t longest = 1000;
    std::vector<std::string>& output = run_of(state).result.output;
    if (output.size() > most_lines)
    {
        return 0;
    }
    std::string line;
    for (int i = 1; i <= lua_gettop(state) && line.size() < longest; ++i)
    {
        line += (i > 1 ? "  " : "") + text_of(state, i);
    }
    output.push_back(output.size() == most_lines ? "(what it prints after this is left out)"
                                                 : shown(line.substr(0, longest)));
    return 0;
}

int to_text(lua_State* state)
{
    luaL_checkany(state, 1);
    const std::string text = text_of(state, 1);
    lua_pushlstring(state, text.data(), text.size());
    return 1;
}

int type_of(lua_State* state)
{
    luaL_checkany(state, 1);
    lua_pushstring(state, type_word(state, 1));
    return 1;
}

int raise(lua_State* state) // error("text")
{
    fail(state, lua_type(state, 1) == LUA_TSTRING ? text_of(state, 1) : "the script stopped here");
}

int check_that(lua_State* state) // assert(value, "text")
{
    if (lua_toboolean(state, 1) != 0)
    {
        return lua_gettop(state);
    }
    fail(state, lua_type(state, 2) == LUA_TSTRING ? text_of(state, 2) : "an assert is false");
}

// What pairs() gives: the next key that still has a value. Its upvalues are the table, its
// keys in their order, and how many of them have been given.
int next_pair(lua_State* state)
{
    check_time(state);
    const int table = lua_upvalueindex(1);
    const int keys = lua_upvalueindex(2);
    const int given = lua_upvalueindex(3);
    for (lua_Integer i = lua_tointeger(state, given) + 1;
         lua_rawgeti(state, keys, i) != LUA_TNIL; ++i)
    {
        lua_pushvalue(state, -1);
        if (lua_rawget(state, table) != LUA_TNIL)
        {
            lua_pushinteger(state, i);
            lua_replace(state, given);
            return 2;
        }
        lua_pop(state, 2);
    }
    return 1; // nil
}

int pairs(lua_State* state)
{
    if (lua_type(state, 1) != LUA_TTABLE)
    {
        fail(state, std::string{"pairs: it goes through a table, not "} + type_word(state, 1));
    }
    if (lua_getmetatable(state, 1) != 0) // only ours have one
    {
        fail(state, "pairs: scene, math, string and table cannot be gone through");
    }
    lua_settop(state, 1);
    const std::vector<Key> keys = keys_of(state, 1, "pairs: ");
    lua_createtable(state, static_cast<int>(keys.size()), 0);
    lua_Integer place = 0;
    for (const Key& key : keys)
    {
        if (key.type == LUA_TSTRING)
        {
            lua_pushlstring(state, key.text.data(), key.text.size());
        }
        else if (key.type == LUA_TBOOLEAN)
        {
            lua_pushboolean(state, static_cast<int>(key.whole));
        }
        else if (key.is_whole)
        {
            lua_pushinteger(state, key.whole);
        }
        else
        {
            lua_pushnumber(state, key.number);
        }
        lua_rawseti(state, -2, ++place);
    }
    lua_pushinteger(state, 0);
    lua_pushcclosure(state, next_pair, 3);
    return 1;
}

int next_item(lua_State* state) // a script can call it itself, with anything
{
    luaL_checktype(state, 1, LUA_TTABLE);
    const lua_Integer last = luaL_checkinteger(state, 2);
    if (last < 0 || last > static_cast<lua_Integer>(longest_list))
    {
        lua_pushnil(state);
        return 1;
    }
    lua_pushinteger(state, last + 1);
    if (lua_rawgeti(state, 1, last + 1) == LUA_TNIL)
    {
        return 1;
    }
    if (last == static_cast<lua_Integer>(longest_list))
    {
        fail(state, "ipairs: a list with more than a million values is too long");
    }
    return 2;
}

int ipairs(lua_State* state)
{
    if (lua_type(state, 1) != LUA_TTABLE)
    {
        fail(state, std::string{"ipairs: it goes through a list, not "} + type_word(state, 1));
    }
    lua_pushcfunction(state, next_item);
    lua_pushvalue(state, 1);
    lua_pushinteger(state, 0);
    return 3;
}

std::string refusal_of_memory(const Run& run)
{
    if (run.out_of_time)
    {
        return too_late;
    }
    if (run.text_refused)
    {
        return too_much_text(run);
    }
    return "the script needs more than " + std::to_string(run.limits.memory >> 20U) +
           " MB of memory";
}

// string.format, which is its first upvalue, for numbers and text. Anything else it would
// write as an address.
int format(lua_State* state)
{
    check_time(state);
    std::size_t size = 0;
    const char* const given = luaL_checklstring(state, 1, &size);
    const std::string pattern(given, size); // with its zeros, past which Lua reads on
    for (std::size_t i = pattern.find('%'); i < pattern.size(); i = pattern.find('%', i + 1))
    {
        i = std::min(pattern.find_first_not_of("-+ #0123456789.", i + 1), pattern.size());
        constexpr std::string_view left_out = "paAq"; // an address, or other text elsewhere
        if (i < pattern.size() && left_out.find(pattern[i]) != std::string_view::npos)
        {
            fail(state, std::string{"format: there is no %"} + pattern[i]);
        }
    }
    for (int i = 2; i <= lua_gettop(state); ++i)
    {
        const int type = lua_type(state, i);
        if (type != LUA_TNUMBER && type != LUA_TSTRING && type != LUA_TBOOLEAN && type != LUA_TNIL)
        {
            fail(state, "format: value " + std::to_string(i - 1) + " is a " +
                            type_word(state, i));
        }
    }
    lua_pushvalue(state, lua_upvalueindex(1));
    lua_insert(state, 1);
    // An error in there would be at no line of the script.
    const int status = lua_pcall(state, lua_gettop(state) - 1, 1, 0);
    if (status != LUA_OK)
    {
        std::string text = status == LUA_ERRMEM ? refusal_of_memory(run_of(state))
                                                : "format: " + text_of(state, -1);
        constexpr std::string_view unnamed = " to '?'"; // called from here, it has no name
        if (const std::size_t at = text.find(unnamed); at != std::string::npos)
        {
            text.erase(at, unnamed.size());
        }
        fail(state, text);
    }
    // Lua makes this text in a way that the allocator does not see as one.
    if (lua_rawlen(state, -1) > run_of(state).limits.text)
    {
        fail(state, too_much_text(run_of(state)));
    }
    return 1;
}

// A name in math, string or table that is left out. The first upvalue is the table's name.
int no_member(lua_State* state)
{
    fail(state, "there is no " + text_of(state, lua_upvalueindex(1)) + '.' +
                    shown(text_of(state, 2).substr(0, 40)) + " in a script");
}

int no_change(lua_State* state)
{
    fail(state, "math, string and table stay as they are. Use a name of your own");
}

// A name that is nothing is an error, and not nil, so that a slip is said.
int no_global(lua_State* state)
{
    fail(state, "there is nothing called " + in_quotes(text_of(state, 2)));
}

// `table`, without Lua's own functions for it: one call of those can go on for hours on a
// list with holes, whose length Lua can take for any number.
int open_lists(lua_State* state)
{
    lua_createtable(state, 0, 4);
    constexpr std::array<luaL_Reg, 5> all{{{"concat", concat},
                                           {"insert", insert},
                                           {"remove", remove},
                                           {"unpack", unpack},
                                           {nullptr, nullptr}}};
    luaL_setfuncs(state, all.data(), 0);
    return 1;
}

// Leaves the table of everything a script can use on the stack.
void push_names(lua_State* state)
{
    lua_createtable(state, 0, 24);
    constexpr std::array<luaL_Reg, 11> own{{{"param", param},
                                            {"random", make_random},
                                            {"print", print},
                                            {"tostring", to_text},
                                            {"type", type_of},
                                            {"error", raise},
                                            {"assert", check_that},
                                            {"pairs", pairs},
                                            {"ipairs", ipairs},
                                            {nullptr, nullptr}}};
    luaL_setfuncs(state, own.data(), 0);
    for (const Maker& maker : makers())
    {
        lua_pushstring(state, maker.name);
        lua_pushcclosure(state, make_object, 1);
        lua_setfield(state, -2, maker.name);
    }
    push_scene(state, run_of(state).scene);
    lua_setfield(state, -2, "scene");

    // Some of a library of Lua's, behind a guard.
    const auto take = [&](const char* name, lua_CFunction open,
                          std::initializer_list<const char*> taken, lua_CFunction instead) {
        lua_pushstring(state, name);
        push_guard(state, no_member, no_change); // in front of nothing so far
        lua_getmetatable(state, -1);
        lua_pushcfunction(state, open);
        lua_call(state, 0, 1);
        lua_createtable(state, 0, static_cast<int>(taken.size()));
        for (const char* const member : taken)
        {
            lua_getfield(state, -2, member);
            if (instead != nullptr)
            {
                lua_pushcclosure(state, instead, 1);
            }
            lua_setfield(state, -2, member);
        }
        // guard, its metatable, the library, what is taken: the last answers first, and
        // for what it lacks the refusal does.
        lua_createtable(state, 0, 1);
        lua_getfield(state, -4, "__index");
        lua_setfield(state, -2, "__index");
        lua_setmetatable(state, -2);
        lua_setfield(state, -3, "__index");
        lua_pop(state, 2);
        lua_setfield(state, -2, name);
    };
    take("math", luaopen_math,
         {"abs",  "acos", "asin", "atan", "ceil", "cos",  "deg",  "exp", "floor", "fmod",
          "huge", "log",  "max",  "min",  "pi",   "rad",  "sin",  "sqrt", "tan",  "tointeger"},
         nullptr);
    take("table", open_lists, {"concat", "insert", "remove", "unpack"}, nullptr);
    take("string", luaopen_string, {"format"}, format);

    // Opening the library gave every text its functions, as in ("x"):rep(1e9). Without them
    // there is no way round the list above.
    lua_pushliteral(state, "");
    lua_pushnil(state);
    lua_setmetatable(state, -2);
    lua_pop(state, 1);

    lua_createtable(state, 0, 1);
    lua_pushcfunction(state, no_global);
    lua_setfield(state, -2, "__index");
    lua_setmetatable(state, -2);
}

void make_types(lua_State* state)
{
    lua_createtable(state, 0, 0);
    lua_setfield(state, LUA_REGISTRYINDEX, handles);
    luaL_newmetatable(state, object_type);
    lua_pushcfunction(state, read_object);
    lua_setfield(state, -2, "__index");
    lua_pushcfunction(state, write_object);
    lua_setfield(state, -2, "__newindex");
    luaL_newmetatable(state, random_type);
    lua_pushcfunction(state, next_random);
    lua_setfield(state, -2, "__call");
    lua_pop(state, 2);
}

// Hands Lua the source in pieces, with a look at the clock before each: a long chain of
// `or` takes time that grows with the square of its length, before the script even runs.
struct Reading
{
    std::string_view rest;
};

const char* read_more(lua_State* state, void* user, std::size_t* size)
{
    constexpr std::size_t piece = 1024;
    std::string_view& rest = static_cast<Reading*>(user)->rest;
    if (late(run_of(state)))
    {
        run_of(state).stopping = true;
        luaL_error(state, "%s", too_late);
    }
    *size = std::min(rest.size(), piece);
    const char* const out = rest.data();
    rest.remove_prefix(*size);
    return *size == 0 ? nullptr : out;
}

// Everything that can fail, called in protected mode: the first argument is the source.
int run_all(lua_State* state)
{
    const std::string_view source = *static_cast<const std::string_view*>(lua_touserdata(state, 1));
    lua_settop(state, 0);
    make_types(state);
    push_names(state);
    // "t": text only. A script that is already compiled could do anything.
    Reading reading{source};
    if (lua_load(state, read_more, &reading, "=line", "t") != LUA_OK)
    {
        return lua_error(state);
    }
    lua_pushvalue(state, 1);
    lua_setupvalue(state, -2, 1); // its names are the table above, and nothing else
    lua_sethook(state, look_in, LUA_MASKCOUNT, counted_at_once);
    lua_call(state, 0, 0);
    return 0;
}

// Gives an error the line of the script it came from, where Lua has not: a function such as
// math.max has no lines of its own.
int find_line(lua_State* state)
{
    std::size_t size = 0;
    const char* const text = lua_tolstring(state, 1, &size);
    if (text == nullptr || std::string_view{text, size}.starts_with("line:"))
    {
        return 1;
    }
    lua_Debug at{};
    for (int level = 1; lua_getstack(state, level, &at) != 0; ++level)
    {
        if (lua_getinfo(state, "l", &at) != 0 && at.currentline > 0)
        {
            luaL_where(state, level);
            lua_insert(state, 1);
            lua_concat(state, 2);
            break;
        }
    }
    return 1;
}

Error read_error(lua_State* state, int status)
{
    const Run& run = run_of(state);
    if (status == LUA_ERRMEM || status < LUA_OK || lua_type(state, -1) != LUA_TSTRING)
    {
        return {static_cast<std::size_t>(std::max(run.last_line, 0)), true,
                status == LUA_ERRMEM ? refusal_of_memory(run) : "the script failed"};
    }
    // "line:12: what is wrong"
    Error out;
    std::string text = text_of(state, -1);
    constexpr std::string_view mark = "line:";
    if (text.starts_with(mark))
    {
        const char* const end = text.data() + text.size();
        const auto read = std::from_chars(text.data() + mark.size(), end, out.line);
        text.erase(0, std::min(static_cast<std::size_t>(read.ptr - text.data()) + 2, text.size()));
    }
    if (text.starts_with("stack overflow"))
    {
        text = "a function calls itself without end";
    }
    else if (text == "C stack overflow")
    {
        text = "too many brackets, .. or blocks inside each other, 200 at most";
    }
    out.message = shown(text.substr(0, 1000));
    return out;
}
} // namespace

std::string describe(const Error& error)
{
    return error.line == 0 ? error.message
                           : (error.near ? "near line " : "line ") + std::to_string(error.line) +
                                 ": " + error.message;
}

Result run_script(std::string_view source, const scene::Scene& scene,
                  std::span<const Chosen> chosen, const Limits& limits)
{
    Run run{scene, chosen, limits};
    if (source.starts_with("\xEF\xBB\xBF"))
    {
        source.remove_prefix(3); // some editors put a byte-order mark there
    }
    if (source.size() > limits.source)
    {
        run.result.errors.push_back(
            {0, false,
             "the script is longer than " + std::to_string(limits.source / 1024) + " KB"});
        return std::move(run.result);
    }
    // A fixed seed, so that pairs() goes the same way every time.
    lua_State* const state = lua_newstate(allocate, &run, 1U);
    if (state == nullptr)
    {
        run.result.errors.push_back(
            {0, false, run.out_of_time ? too_late : "there is no memory for a script"});
        return std::move(run.result);
    }
    *static_cast<Run**>(lua_getextraspace(state)) = &run;
    lua_pushcfunction(state, find_line);
    lua_pushcfunction(state, run_all);
    lua_pushlightuserdata(state, &source);
    const int status = lua_pcall(state, 1, 0, 1);
    if (status != LUA_OK)
    {
        run.result.errors.push_back(read_error(state, status));
        run.result.made.clear();
    }
    lua_close(state);
    run.result.instructions = run.instructions;
    const std::chrono::duration<double> taken = std::chrono::steady_clock::now() - run.started;
    run.result.seconds = taken.count();
    return std::move(run.result);
}

Added add_to(scene::Timeline& run, const std::vector<Made>& made)
{
    Added out;
    std::vector<scene::Change> group;
    for (const Made& each : made)
    {
        const scene::Id id = run.new_id();
        out.ids.push_back(id);
        Object object = each.object;
        for (const char* const end : {"a", "b"})
        {
            for (Real& place : scenario::values_of(object, end))
            {
                place = static_cast<Real>(out.ids[static_cast<std::size_t>(place) - 1]);
            }
        }
        group.push_back(scene::Add{{id, each.name, std::move(object)}});
    }
    for (const scene::Problem& problem : run.change(std::move(group)))
    {
        const auto place = std::find(out.ids.begin(), out.ids.end(), problem.id);
        const bool known = problem.id != scene::no_id && place != out.ids.end();
        out.errors.push_back(
            {known ? made[static_cast<std::size_t>(place - out.ids.begin())].line : 0, false,
             scene::describe(problem)});
    }
    if (!out.ok())
    {
        out.ids.clear();
    }
    return out;
}
} // namespace malloy::script
