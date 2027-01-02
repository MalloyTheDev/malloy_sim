#include <malloy/formula/formula.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <numbers>
#include <system_error>
#include <utility>

#include <malloy/formula/detail/text.hpp>

// From text to a checked formula, or to one sentence about what is wrong with it.
namespace malloy::formula
{
using detail::Op;
using math::Real;

namespace
{
struct Function
{
    const char* name;
    std::size_t parts;
    Op op;
    const char* example; // what stands between its brackets
};
constexpr std::array<Function, 12> functions{{{"abs", 1, Op::Abs, "x"},
                                              {"sqrt", 1, Op::Sqrt, "x"},
                                              {"exp", 1, Op::Exp, "x"},
                                              {"log", 1, Op::Log, "x"},
                                              {"sin", 1, Op::Sin, "x"},
                                              {"cos", 1, Op::Cos, "x"},
                                              {"tan", 1, Op::Tan, "x"},
                                              {"atan2", 2, Op::Atan2, "y, x"},
                                              {"min", 2, Op::Min, "x, y"},
                                              {"max", 2, Op::Max, "x, y"},
                                              {"clamp", 3, Op::Clamp, "x, low, high"},
                                              {"if", 3, Op::If, "x > 0, a, b"}}};
constexpr std::string_view pi = "pi";

const Function* function_of(std::string_view name)
{
    const auto at = std::find_if(functions.begin(), functions.end(),
                                 [&](const Function& f) { return name == f.name; });
    return at == functions.end() ? nullptr : &*at;
}

char lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }

// How many letters have to change to make one into the other, without regard to case.
std::size_t distance_between(std::string_view a, std::string_view b)
{
    std::vector<std::size_t> row(b.size() + 1);
    for (std::size_t j = 0; j < row.size(); ++j)
    {
        row[j] = j;
    }
    for (std::size_t i = 1; i <= a.size(); ++i)
    {
        std::size_t corner = row[0];
        row[0] = i;
        for (std::size_t j = 1; j <= b.size(); ++j)
        {
            const std::size_t same_letter = corner + (lower(a[i - 1]) == lower(b[j - 1]) ? 0 : 1);
            corner = row[j];
            row[j] = std::min({row[j] + 1, row[j - 1] + 1, same_letter});
        }
    }
    return row.back();
}

// A piece of what was typed, for a message: by its first and last letters when it is long,
// and with a space for a tab.
std::string shown(std::string_view piece)
{
    constexpr std::size_t most = 40;
    std::string out{piece};
    if (piece.size() > most)
    {
        out = std::string{piece.substr(0, most / 2)} + "..." +
              std::string{piece.substr(piece.size() - most / 2)};
    }
    std::replace(out.begin(), out.end(), '\t', ' ');
    return out;
}

// Said after the name of the thing.
std::string unit_words(const Unit& unit)
{
    return has_none(unit) ? "has no unit" : "is in " + to_text(unit);
}
} // namespace

std::string name_error(std::string_view name)
{
    if (name.empty() || name.size() > 40)
    {
        return "A name needs 1 to 40 letters.";
    }
    if (!detail::is_letter(name[0]) ||
        !std::all_of(name.begin(), name.end(),
                     [](char c) { return detail::is_letter(c) || detail::is_digit(c); }))
    {
        return "A name is made of letters from a to z, digits and _, and starts with a letter.";
    }
    return name == pi || function_of(name) != nullptr
               ? std::string{name} + " already means something in a formula."
               : std::string{};
}

// Reads from left to right, one function for each strength of binding, and puts out the
// steps in the order they are worked out in.
class Parser
{
public:
    Parser(std::string_view text, std::span<const Name> names, std::optional<Unit> wanted,
           bool units)
        : text_{text}, names_{names}, wanted_{wanted}, units_{units}
    {
    }

    std::variant<Formula, Problem> read()
    {
        out_.text_ = text_;
        out_.names_ = names_.size();
        check_names();
        if (!problem_ && text_.size() > max_text)
        {
            fail(max_text, text_.size() - max_text,
                 "A formula can have at most " + std::to_string(max_text) + " characters.");
        }
        if (problem_)
        {
            return *problem_;
        }
        skip();
        if (at_ == text_.size())
        {
            fail(0, text_.size(), "The formula is empty.");
            return *problem_;
        }
        const Part all = sum();
        if (!problem_ && at_ < text_.size())
        {
            stray();
        }
        if (!problem_ && units_)
        {
            check_result(all);
        }
        if (problem_)
        {
            return *problem_;
        }
        out_.unit_ = units_ ? all.unit : Unit{};
        out_.operations_ = operations_;
        return std::move(out_);
    }

private:
    // A piece of the formula that has been read.
    struct Part
    {
        std::size_t from{0};
        std::size_t to{0};
        Unit unit{};
        bool any{false};   // a plain 0, which fits every unit
        bool fixed{false}; // the same for all values, and then it is one step
    };

    // --- Messages ---

    // The first problem is the one that is told.
    void fail(std::size_t at, std::size_t length, std::string say)
    {
        if (!problem_)
        {
            // What is missing at the end has no letters of its own to point at.
            at = std::min(at, text_.size());
            problem_ = Problem{at, std::min(length, text_.size() - at), std::move(say)};
        }
    }
    void fail(const Part& part, std::string say)
    {
        fail(part.from, part.to - part.from, std::move(say));
    }
    std::string words(const Part& part) const
    {
        return shown(text_.substr(part.from, part.to - part.from));
    }

    void check_names()
    {
        if (names_.size() > max_names)
        {
            fail(0, 0,
                 "A formula can have at most " + std::to_string(max_names) + " names to use.");
        }
        for (std::size_t i = 0; i < names_.size() && !problem_; ++i)
        {
            if (std::string error = name_error(names_[i].name); !error.empty())
            {
                fail(0, 0, std::move(error));
            }
            for (std::size_t j = 0; j < i; ++j)
            {
                if (names_[i].name == names_[j].name)
                {
                    fail(0, 0, "There are two things called " + names_[i].name + ".");
                }
            }
        }
    }

    void check_result(const Part& all)
    {
        if (wanted_ && !all.any && !same(all.unit, *wanted_))
        {
            const std::string want =
                has_none(*wanted_) ? "a number without a unit" : to_text(*wanted_);
            fail(all, "The formula " +
                          (has_none(all.unit) ? std::string{"gives a number without a unit"}
                                              : "gives " + to_text(all.unit)) +
                          ", and it should give " + want + ".");
        }
    }

    // Says why what comes next cannot follow.
    void stray()
    {
        const char c = text_[at_];
        if (c == ')')
        {
            fail(at_, 1, "This bracket closes nothing.");
        }
        else if (c == ',')
        {
            fail(at_, 1,
                 "A comma only stands between the parts of a function. A decimal is written with "
                 "a point, as in 1.5.");
        }
        else if (c == '<' || c == '>')
        {
            fail(at_, 1,
                 "A comparison only works as the first part of if, as in if(speed > 0, a, b).");
        }
        else if (c == '=')
        {
            fail(at_, 1, "A formula has no =. Write only what it should give.");
        }
        else if (detail::is_letter(c) || detail::is_digit(c) || c == '(' || c == '.')
        {
            fail(at_, 1, "Something is missing before this, such as * or +.");
        }
        else
        {
            unknown_character();
        }
    }
    // The character is not repeated, since it may be one that no screen can show. The
    // place says which it is.
    void unknown_character()
    {
        const std::string_view c = detail::character(text_, at_);
        std::string say = "This character is not used in a formula.";
        if (c == "\xE2\x88\x92" || c == "\xE2\x80\x93" || c == "\xE2\x80\x94") // minus, dashes
        {
            say = "This dash is not a minus sign. Type - instead.";
        }
        else if (c == "\xC3\x97" || c == "\xC2\xB7" || c == "\xE2\x8B\x85") // times, dots
        {
            say = "Type * to multiply.";
        }
        else if (c == "\xC2\xB2" || c == "\xC2\xB3") // small 2 and 3
        {
            say = "Type a power with ^, as in speed^2.";
        }
        fail(at_, c.size(), std::move(say));
    }

    // --- Steps ---

    // Adds an operation on the last `parts` values. When all of them are plain numbers it
    // is worked out here and now.
    void add(Op op, std::size_t parts, const Part& part)
    {
        out_.steps_.push_back({op, 0, 0.0});
        if (part.fixed)
        {
            Formula alone;
            alone.steps_.assign(out_.steps_.end() - static_cast<std::ptrdiff_t>(parts) - 1,
                                out_.steps_.end());
            const Real result = alone.value({});
            if (!std::isfinite(result))
            {
                fail(part, words(part) + " is not a number that can be used.");
                return;
            }
            out_.steps_.resize(out_.steps_.size() - parts - 1);
            out_.steps_.push_back({Op::Number, 0, result});
        }
        waiting_ -= parts - 1;
    }
    void add_value(const detail::Step& step)
    {
        out_.steps_.push_back(step);
        ++waiting_;
        out_.depth_ = std::max(out_.depth_, waiting_);
    }
    void count_operation(std::size_t at, std::size_t length)
    {
        if (++operations_ > max_operations)
        {
            fail(at, length,
                 "The formula is too long: it can have at most " + std::to_string(max_operations) +
                     " operations.");
        }
    }

    // --- Units ---

    // Two parts that have to be in the same unit, and the unit they are in.
    Part together(const Part& a, const Part& b, const char* what)
    {
        const Part out{a.from, b.to, a.any ? b.unit : a.unit, a.any && b.any, a.fixed && b.fixed};
        if (!problem_ && units_ && !a.any && !b.any && !same(a.unit, b.unit))
        {
            std::string say = words(a) + " " + unit_words(a.unit) + " and " + words(b) + " " +
                              unit_words(b.unit) + ", so they can't be " + what + ".";
            // The usual cause: a length typed as a bare number.
            const Part& bare = a.fixed ? a : b;
            const Part& other = a.fixed ? b : a;
            if (bare.fixed && has_none(bare.unit) && !has_none(other.unit))
            {
                say += " Give " + words(bare) + " a name and the unit " + to_text(other.unit) + ".";
            }
            fail(out, std::move(say));
        }
        return out;
    }

    void want_no_unit(const Part& part, const std::string& who)
    {
        if (!problem_ && units_ && !part.any && !has_none(part.unit))
        {
            fail(part, who + " needs a number without a unit, and " + words(part) + " is in " +
                           to_text(part.unit) + ".");
        }
    }

    void check_unit_size(const Part& part)
    {
        for (Real Unit::*const base : detail::bases)
        {
            if (units_ && !(std::abs(part.unit.*base) <= detail::max_exponent))
            {
                fail(part, "The unit of " + words(part) + " has a power above 100.");
            }
        }
    }

    // --- Reading ---

    void skip()
    {
        while (at_ < text_.size() && detail::is_space(text_[at_]))
        {
            ++at_;
        }
    }
    bool next_is(char c)
    {
        skip();
        return at_ < text_.size() && text_[at_] == c;
    }
    bool take(char c)
    {
        const bool here = next_is(c);
        at_ += here ? 1 : 0;
        return here;
    }

    // a + b - c
    Part sum()
    {
        Part left = product();
        while (!problem_ && (next_is('+') || next_is('-')))
        {
            const bool plus = text_[at_] == '+';
            count_operation(at_, 1);
            ++at_;
            const Part right = product();
            left = together(left, right, plus ? "added" : "subtracted");
            if (!problem_)
            {
                add(plus ? Op::Add : Op::Subtract, 2, left);
            }
        }
        return left;
    }

    // a * b / c
    Part product()
    {
        Part left = signed_part();
        while (!problem_ && (next_is('*') || next_is('/')))
        {
            const bool multiplied = text_[at_] == '*';
            count_operation(at_, 1);
            ++at_;
            const Part right = signed_part();
            left = Part{left.from, right.to,
                        multiplied ? times(left.unit, right.unit) : over(left.unit, right.unit),
                        false, left.fixed && right.fixed};
            check_unit_size(left);
            if (!problem_)
            {
                add(multiplied ? Op::Multiply : Op::Divide, 2, left);
            }
        }
        return left;
    }

    // -a, and a power binds closer: -a^2 is -(a^2)
    Part signed_part()
    {
        skip();
        const std::size_t from = at_;
        // Every way to go deeper passes here, so this bounds the calls within calls.
        if (++nesting_ > max_nesting + 1)
        {
            fail(from, 1,
                 "This goes too deep: at most " + std::to_string(max_nesting) +
                     " brackets or powers inside each other.");
        }
        bool negative = false;
        while (!problem_ && (next_is('-') || next_is('+')))
        {
            negative = negative != (text_[at_] == '-');
            count_operation(at_, 1);
            ++at_;
        }
        Part out = problem_ ? Part{} : raised();
        out.from = from;
        if (negative && !problem_)
        {
            add(Op::Negative, 1, out);
        }
        --nesting_;
        return out;
    }

    // a^b^c is a^(b^c), and a^-b works
    Part raised()
    {
        const Part base = single();
        if (problem_ || !next_is('^'))
        {
            return base;
        }
        count_operation(at_, 1);
        ++at_;
        const Part exponent = signed_part();
        want_no_unit(exponent, "A power");
        if (problem_)
        {
            return base;
        }
        Part out{base.from, exponent.to, base.unit, false, base.fixed && exponent.fixed};
        if (exponent.fixed && !base.fixed)
        {
            // The power is known, so the unit of the result is, and the number becomes a
            // part of the operation.
            const Real p = out_.steps_.back().number;
            out.unit = power(base.unit, p);
            check_unit_size(out);
            out_.steps_.pop_back();
            --waiting_;
            const Op op = p == 2.0 ? Op::Square : p == 3.0 ? Op::Cube : Op::PowerOf;
            out_.steps_.push_back({op, 0, p});
            return out;
        }
        if (units_ && !exponent.fixed && !base.any && !has_none(base.unit))
        {
            fail(out, words(base) + " is in " + to_text(base.unit) +
                          ", so its power has to be a plain number, such as 2 or 2.1.");
            return out;
        }
        add(Op::Power, 2, out);
        return out;
    }

    // A number, a name, a function or a bracket.
    Part single()
    {
        skip();
        const std::size_t from = at_;
        if (at_ == text_.size())
        {
            fail(at_, 0, "The formula stops here, and something should follow.");
            return {};
        }
        const char c = text_[at_];
        if (detail::is_digit(c) || c == '.')
        {
            return typed_number();
        }
        if (detail::is_letter(c))
        {
            while (at_ < text_.size() &&
                   (detail::is_letter(text_[at_]) || detail::is_digit(text_[at_])))
            {
                ++at_;
            }
            return named(from, text_.substr(from, at_ - from));
        }
        if (c == '(')
        {
            ++at_;
            Part inside = sum();
            close(from);
            inside.from = from;
            inside.to = at_;
            return inside;
        }
        if (std::string_view{"),*/^<>="}.find(c) != std::string_view::npos)
        {
            fail(at_, 1, "Something is missing before this " + std::string{c} + ".");
            return {};
        }
        unknown_character();
        return {};
    }

    void close(std::size_t open)
    {
        if (problem_ || take(')'))
        {
            return;
        }
        if (at_ < text_.size())
        {
            stray();
        }
        fail(open, 1, "This bracket is never closed.");
    }

    Part typed_number()
    {
        const std::size_t from = at_;
        Real number = 0.0;
        const auto [end, error] =
            std::from_chars(text_.data() + at_, text_.data() + text_.size(), number);
        if (error == std::errc::invalid_argument)
        {
            fail(at_, 1, "A point alone is not a number.");
            return {};
        }
        at_ = static_cast<std::size_t>(end - text_.data());
        if (error != std::errc{})
        {
            fail(from, at_ - from, "This number is too large or too small to be used.");
            return {};
        }
        if (at_ < text_.size() && (detail::is_letter(text_[at_]) || text_[at_] == '.'))
        {
            fail(from, at_ - from + 1,
                 text_[at_] == '.' ? "This number has two points."
                                   : "Put * between a number and a name, as in 2 * mass.");
            return {};
        }
        add_value({Op::Number, 0, number});
        return {from, at_, {}, number == 0.0, true};
    }

    Part named(std::size_t from, std::string_view name)
    {
        if (name == pi)
        {
            add_value({Op::Number, 0, std::numbers::pi_v<Real>});
            return {from, at_, {}, false, true};
        }
        if (const Function* const function = function_of(name))
        {
            return call(from, *function);
        }
        const auto known = std::find_if(names_.begin(), names_.end(),
                                        [&](const Name& n) { return n.name == name; });
        if (known == names_.end())
        {
            unknown(from, name);
            return {};
        }
        if (next_is('('))
        {
            fail(at_, 1,
                 std::string{name} +
                     " is not a function. Put * before the bracket to multiply.");
            return {};
        }
        const auto index = static_cast<std::size_t>(known - names_.begin());
        if (!out_.uses(index))
        {
            out_.used_.push_back(index);
        }
        add_value({Op::Name, index, 0.0});
        return {from, from + name.size(), known->unit, false, false};
    }

    void unknown(std::size_t from, std::string_view name)
    {
        // The nearest name, when it is near enough to be what was meant.
        std::string nearest;
        std::size_t best = std::max<std::size_t>(1, name.size() / 3) + 1;
        const auto look = [&](std::string_view other)
        {
            const std::size_t d = distance_between(name, other);
            if (d < best && d < other.size())
            {
                best = d;
                nearest = other;
            }
        };
        for (const Name& n : names_)
        {
            look(n.name);
        }
        for (const Function& f : functions)
        {
            look(f.name);
        }
        look(pi);
        std::string say = "There is nothing called " + shown(name) + " here.";
        if (!nearest.empty())
        {
            say += " Did you mean " + nearest + "?";
        }
        else if (!names_.empty())
        {
            say += " The names to use are ";
            constexpr std::size_t most = 12;
            for (std::size_t i = 0; i < names_.size() && i < most; ++i)
            {
                say += (i == 0 ? "" : ", ") + names_[i].name;
            }
            say += names_.size() > most ? " and others." : ".";
        }
        fail(from, name.size(), std::move(say));
    }

    Part call(std::size_t from, const Function& function)
    {
        const std::string name = function.name;
        if (!next_is('('))
        {
            fail(from, name.size(),
                 name + " needs brackets after it, as in " + name + "(" + function.example + ").");
            return {};
        }
        const std::size_t open = at_++;
        count_operation(from, name.size());
        std::array<Part, 3> parts{};
        bool fixed = true;
        std::size_t count = 0;
        do
        {
            const Part part = function.op == Op::If && count == 0 ? comparison() : sum();
            if (problem_)
            {
                return {};
            }
            if (count < parts.size())
            {
                parts[count] = part;
            }
            fixed = fixed && part.fixed;
            ++count;
        } while (take(','));
        close(open);
        if (!problem_ && count != function.parts)
        {
            fail(from, at_ - from,
                 name + " needs " + std::to_string(function.parts) +
                     (function.parts == 1 ? " part" : " parts") +
                     " between its brackets, and this has " + std::to_string(count) + ".");
        }
        if (problem_)
        {
            return {};
        }

        Part out{from, at_, {}, false, fixed};
        if (function.op == Op::Abs || function.op == Op::Sqrt)
        {
            out.unit = power(parts[0].unit, function.op == Op::Sqrt ? 0.5 : 1.0);
            out.any = parts[0].any;
        }
        else if (function.parts == 1)
        {
            want_no_unit(parts[0], name);
        }
        else
        {
            // Each against the first that has a unit to compare with.
            const Part* measure = nullptr;
            for (std::size_t i = function.op == Op::If ? 1 : 0; i < count; ++i)
            {
                if (measure != nullptr)
                {
                    together(*measure, parts[i], "used together here");
                }
                else if (!parts[i].any)
                {
                    measure = &parts[i];
                }
            }
            if (function.op != Op::Atan2) // an angle has no unit
            {
                out.unit = measure != nullptr ? measure->unit : Unit{};
                out.any = measure == nullptr;
            }
        }
        if (!problem_)
        {
            add(function.op, count, out);
        }
        return out;
    }

    // The first part of an if. Not a number of its own: nothing else can use it.
    Part comparison()
    {
        const Part left = sum();
        if (problem_)
        {
            return {};
        }
        skip();
        if (at_ == text_.size() || (text_[at_] != '<' && text_[at_] != '>'))
        {
            if (at_ < text_.size() && text_[at_] != ',' && text_[at_] != ')')
            {
                fail(at_, 1, "The first part of if compares with <, >, <= or >=.");
            }
            fail(left, "The first part of if needs a comparison, as in if(speed > 0, a, b).");
            return {};
        }
        const bool less = text_[at_] == '<';
        count_operation(at_, 1);
        ++at_;
        const bool or_same = at_ < text_.size() && text_[at_] == '=';
        at_ += or_same ? 1 : 0;
        const Part right = sum();
        const Part both = together(left, right, "compared");
        if (!problem_)
        {
            add(less ? (or_same ? Op::LessOrSame : Op::Less)
                     : (or_same ? Op::GreaterOrSame : Op::Greater),
                2, both);
        }
        return {both.from, both.to, {}, false, both.fixed};
    }

    std::string_view text_;
    std::span<const Name> names_;
    std::optional<Unit> wanted_;
    bool units_{true};

    Formula out_;
    std::optional<Problem> problem_;
    std::size_t at_{0};
    std::size_t nesting_{0};
    std::size_t operations_{0};
    std::size_t waiting_{0}; // how many values wait for an operation
};

std::variant<Formula, Problem> compile(std::string_view text, std::span<const Name> names,
                                       std::optional<Unit> wanted, bool units)
{
    return Parser{text, names, wanted, units}.read();
}
} // namespace malloy::formula
