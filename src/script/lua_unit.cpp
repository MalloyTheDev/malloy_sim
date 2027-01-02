// Lua 5.5.1, compiled as C++ in this one file: its core and the two libraries that
// scripts get functions from, of which script.cpp hands on some. Input, output, packages,
// the system, coroutines and debugging are not in the program at all.
//
// As C++ an error in Lua is an exception and runs the destructors of the functions it
// leaves. As C it would jump over them.
//
// This file gets none of the project's warning flags: what is in it is Lua's.

// Nothing in Lua may read the clock or an address, so that a script gives the same objects
// every time.
#define luai_makeseed() 0U
// A function that calls itself without end stops here, and the error names its line.
#define LUAI_MAXSTACK 100000

#define LUA_CORE
#define LUA_LIB
#include <lprefix.h>

#include <assert.h>
#include <ctype.h>
#include <errno.h>
#include <float.h>
#include <limits.h>
#include <locale.h>
#include <math.h>
#include <setjmp.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <luaconf.h>

#include <cmath>
#include <string>
#include <type_traits>

// Numbers and text are the same on every computer, whatever country it is set to and
// however its C library writes what is not a number.
namespace
{
// snprintf with one value, with a point in every number and one way to write nan.
template <class T> int write_value(char* to, std::size_t room, const char* how, T value)
{
    const int length = snprintf(to, room, how, value);
    if constexpr (std::is_floating_point_v<T>)
    {
        if (!std::isfinite(value))
        {
            const char* const flags = how + 1 + strspn(how + 1, "-+ #0");
            const int width = atoi(flags);
            const bool left = memchr(how, '-', static_cast<std::size_t>(flags - how)) != nullptr;
            const char* const text = std::isnan(value) ? "nan" : value > 0 ? "inf" : "-inf";
            return snprintf(to, room, "%*s", left ? -width : width, text);
        }
        const char* const point = localeconv()->decimal_point;
        char* const at = strcmp(point, ".") == 0 ? nullptr : strstr(to, point);
        if (at != nullptr)
        {
            *at = '.';
            const char* const after = at + strlen(point); // which can be two bytes long
            memmove(at + 1, after, strlen(after) + 1);
            return static_cast<int>(strlen(to));
        }
    }
    return length;
}

// strtod, for which a number has a point and nothing else.
double read_value(const char* text, char** end)
{
    const std::string point = localeconv()->decimal_point;
    if (point == ".")
    {
        return strtod(text, end);
    }
    std::string local{text};
    for (std::size_t at = local.find(point); at != std::string::npos; at = local.find(point))
    {
        local[at] = '?';
    }
    const std::size_t dot = local.find('.');
    if (dot != std::string::npos)
    {
        local.replace(dot, 1, point);
    }
    char* stop = nullptr;
    const double value = strtod(local.c_str(), &stop);
    if (end != nullptr)
    {
        std::size_t read = static_cast<std::size_t>(stop - local.c_str());
        read -= dot != std::string::npos && read > dot ? point.size() - 1 : 0;
        *end = const_cast<char*>(text) + read;
    }
    return value;
}
} // namespace

#undef l_sprintf
#define l_sprintf(to, room, how, value) write_value(to, room, how, value)
#undef lua_str2number
#define lua_str2number(text, end) read_value(text, end)
#undef lua_getlocaledecpoint
#define lua_getlocaledecpoint() '.'
#define strcoll strcmp

// The order is that of Lua's own onelua.c.
#include <lzio.c>
#include <lctype.c>
#include <lopcodes.c>
#include <lmem.c>
#include <lundump.c>
#include <ldump.c>
#include <lstate.c>
#include <lgc.c>
#include <llex.c>
#include <lcode.c>
#include <lparser.c>
#include <ldebug.c>
#include <lfunc.c>
#include <lobject.c>
#include <ltm.c>
#include <lstring.c>

// What `#` of a list with holes gives is any of its ends. Lua's own search starts where the
// table happens to be divided, which depends on addresses when a key is an object or a
// table. This one looks only at what is in the list.
#define luaH_getn luaH_getn_of_lua
#include <ltable.c>
#undef luaH_getn
lua_Unsigned luaH_getn(lua_State*, Table* list)
{
    const auto has = [list](lua_Unsigned place)
    {
        TValue value;
        return !tagisempty(luaH_getint(list, l_castU2S(place), &value));
    };
    lua_Unsigned low = 0;
    lua_Unsigned high = 1;
    while (has(high))
    {
        low = high;
        if (high > l_castS2U(LUA_MAXINTEGER) / 2)
        {
            return low;
        }
        high *= 2;
    }
    while (high - low > 1)
    {
        const lua_Unsigned middle = low + (high - low) / 2;
        (has(middle) ? low : high) = middle;
    }
    return low;
}

#include <ldo.c>
#include <lvm.c>
#include <lapi.c>

#include <lauxlib.c>
#include <lmathlib.c>
#include <lstrlib.c>
