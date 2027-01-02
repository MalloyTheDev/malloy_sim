#include <malloy/scene/file.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <istream>
#include <iterator>
#include <locale>
#include <map>
#include <set>
#include <span>
#include <sstream>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/settings.hpp>

namespace malloy::scene
{
namespace
{
using scenario::Object;
using scenario::ObjectKind;
using scenario::ScenarioType;

constexpr std::string_view first_word = "malloy_scene";
constexpr int version = 1;

// What a file may ask for. The objects of a scene and the work of a step have limits of
// their own, which begin() asks the parser about; these keep the reading itself small.
constexpr std::size_t max_line = 1U << 16U;
constexpr std::size_t max_things = 101000; // the parser takes 1,000 planes beside 100,000
constexpr std::size_t max_changes = 1000000;
constexpr std::size_t max_others = 10000; // checks, prints, and lines of notes
constexpr std::size_t max_errors = 100;
// Making one change copies every object there is. This is minutes of that.
constexpr double max_copies = 1e10;

// --- Words for the kinds of things ---

struct KindWord
{
    ObjectKind kind;
    const char* word;
};
// The words of a scenario file, and one more: there a ball is a body with the moments
// of inertia of one.
constexpr std::array<KindWord, 16> kind_words{{{ObjectKind::Body3, "body3"},
                                               {ObjectKind::Particle3, "particle3"},
                                               {ObjectKind::Box3, "rigid_box3d"},
                                               {ObjectKind::Shape3, "rigid_shape3d"},
                                               {ObjectKind::Sphere3, "rigid_sphere3d"},
                                               {ObjectKind::RigidBody3, "rigid_body3d"},
                                               {ObjectKind::Plane3, "plane3"},
                                               {ObjectKind::SpringNode3, "spring_body3"},
                                               {ObjectKind::Spring, "spring"},
                                               {ObjectKind::Charge3, "charge3"},
                                               {ObjectKind::Car, "car"},
                                               {ObjectKind::Stretch, "stretch"},
                                               {ObjectKind::Tank, "tank"},
                                               {ObjectKind::Junction, "junction"},
                                               {ObjectKind::Lake, "lake"},
                                               {ObjectKind::Pipe, "pipe"}}};

constexpr std::array<ScenarioType, 7> sciences{
    ScenarioType::NBody3D,   ScenarioType::Particles3D, ScenarioType::Rigid3D,
    ScenarioType::Springs3D, ScenarioType::Charges3D,   ScenarioType::Cars,
    ScenarioType::Pipes};

std::size_t value_count(ObjectKind kind)
{
    std::size_t count = 0;
    for (const scenario::Field& field : scenario::fields(kind))
    {
        count += field.count;
    }
    return count;
}

// A word of a file as an error may show it: what is not printable ASCII is written as
// \xNN, and a long one is cut. An error goes to a terminal (issue #28).
std::string shown(std::string_view word)
{
    constexpr std::size_t most = 64;
    constexpr std::string_view digits = "0123456789abcdef";
    std::string out = "'";
    for (const char c : word.substr(0, most))
    {
        const auto byte = static_cast<unsigned char>(c);
        if (byte < 0x20 || byte >= 0x7F || c == '\\' || c == '\'')
        {
            out += "\\x";
            out += digits[byte >> 4U];
            out += digits[byte & 0x0FU];
        }
        else
        {
            out += c;
        }
    }
    return out + (word.size() > most ? "'..." : "'");
}

// --- Writing ---

// A character that no line of a file may have. Names and words of a file are shown in a
// terminal, which would obey them (issue #28).
bool is_control(char c)
{
    const auto byte = static_cast<unsigned char>(c);
    return (byte < 0x20 && c != '\t') || byte == 0x7F;
}

// A text, line by line, each as a statement of its own. The lines are what stands between
// the \n of it, so one that ends with \n has an empty last line. An empty text has none.
// What no text may have is written as it is, so that reading it back refuses it.
void put_lines(std::ostream& out, std::string_view text)
{
    while (!text.empty())
    {
        const std::size_t end = text.find('\n');
        out << "\ntext \"";
        for (const char c : text.substr(0, end))
        {
            out << (c == '"' || c == '\\' ? "\\" : "") << c;
        }
        out << '"';
        if (end == std::string_view::npos)
        {
            return;
        }
        text.remove_prefix(end + 1);
        if (text.empty())
        {
            out << "\ntext \"\"";
        }
    }
}

// What was built: `same` when it is the text of the recipe as this file has it.
void put_built(std::ostream& out, const std::string& built, const Recipe* recipe)
{
    if (recipe != nullptr && recipe->text == built)
    {
        out << " same";
        return;
    }
    put_lines(out, built);
}

// Text between quotes. A name has no control characters. Notes may, and lose them.
void put_text(std::ostream& out, std::string_view text)
{
    out << " \"";
    for (const char c : text)
    {
        if (c == '"' || c == '\\')
        {
            out << '\\';
        }
        out << (is_control(c) ? ' ' : c);
    }
    out << '"';
}

void put(std::ostream& out, std::span<const Real> values)
{
    for (const Real value : values)
    {
        out << ' ' << scenario::format_exact(value);
    }
}

void put_thing(std::ostream& out, const Thing& thing, Id science)
{
    const auto word = std::find_if(kind_words.begin(), kind_words.end(), [&](const KindWord& k) {
        return k.kind == thing.object.kind;
    });
    out << ' ' << thing.id << " in " << science << ' '
        << (word == kind_words.end() ? scenario::key(thing.object.kind) : word->word);
    put_text(out, thing.name);
    put(out, thing.object.values);
    if (thing.origin != Origin{})
    {
        out << " from " << thing.origin.recipe;
        put_text(out, thing.origin.item);
    }
    if (const Shown& drawn = thing.shown; drawn != Shown{})
    {
        out << " shown " << drawn.model << " at";
        put(out, std::array{drawn.at.x, drawn.at.y, drawn.at.z});
        out << " axes";
        put(out, std::array{drawn.turn.w, drawn.turn.v.x, drawn.turn.v.y, drawn.turn.v.z});
        out << (drawn.parts.empty() ? "" : " parts");
        for (const std::uint32_t part : drawn.parts)
        {
            out << ' ' << part;
        }
    }
}

void put_model(std::ostream& out, const ModelFile& model)
{
    out << "\nmodel " << model.id << " glb";
    put_text(out, model.name);
    put_text(out, model.file);
    out << ' ' << model.hash << ' ' << model.bytes;
    put(out, std::array{model.scale});
    put_text(out, model.credit);
}

void put_change(std::ostream& out, const Change& change, const Scene& scene)
{
    const Id science = scene.science.id;
    if (const Add* const add = std::get_if<Add>(&change))
    {
        out << " add";
        put_thing(out, add->thing, science);
    }
    else if (const Remove* const remove = std::get_if<Remove>(&change))
    {
        out << " remove " << remove->id;
    }
    else if (const Set* const set = std::get_if<Set>(&change))
    {
        out << " set " << set->id << ' ' << set->field;
        put(out, set->values);
    }
    else if (const SetName* const named = std::get_if<SetName>(&change))
    {
        out << " name " << named->id;
        put_text(out, named->name);
    }
    else if (const SetSetting* const setting = std::get_if<SetSetting>(&change))
    {
        out << " setting " << setting->science << ' ' << setting->name;
        put(out, setting->values);
    }
    else if (const Push* const push = std::get_if<Push>(&change))
    {
        out << " push " << push->id;
        put(out, std::array{push->impulse.x, push->impulse.y, push->impulse.z});
        if (push->at)
        {
            out << " at";
            put(out, std::array{push->at->x, push->at->y, push->at->z});
        }
    }
    else if (const Pour* const pour = std::get_if<Pour>(&change))
    {
        out << " pour " << pour->id;
        put(out, std::array{pour->volume});
    }
    else if (const Build* const build = std::get_if<Build>(&change))
    {
        out << " build " << build->recipe;
        put_built(out, build->text, find_recipe(scene, build->recipe));
    }
}

// --- Reading ---

// The words of one line. The first thing that is wrong is kept, and whatever is asked
// after that gives nothing, so a statement can be read through and judged at its end.
class Line
{
public:
    explicit Line(std::string_view text) : rest_{text} { skip(); }

    bool more() const { return !rest_.empty() && error_.empty(); }
    const std::string& error() const { return error_; }
    void fail(std::string reason)
    {
        if (error_.empty())
        {
            error_ = std::move(reason);
        }
    }

    std::string_view word(const char* what)
    {
        if (!more())
        {
            fail(std::string{"needs "} + what);
            return {};
        }
        const std::string_view out = rest_.substr(0, rest_.find_first_of(" \t"));
        rest_.remove_prefix(out.size());
        skip();
        return out;
    }

    // A word of ASCII letters, digits and underscores, as every name in the code is.
    std::string plain_word(const char* what)
    {
        const std::string_view out = word(what);
        const bool plain = std::all_of(out.begin(), out.end(), [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                   c == '_';
        });
        if (!plain)
        {
            fail(std::string{"needs "} + what + ", not " + shown(out));
        }
        return std::string{out};
    }

    // The next word, without taking it.
    std::string_view ahead() const { return rest_.substr(0, rest_.find_first_of(" \t")); }

    template <class N>
    N number(const char* what)
    {
        N out{};
        const std::string_view text = word(what);
        if (!error_.empty())
        {
            return {};
        }
        const auto [end, code] = std::from_chars(text.data(), text.data() + text.size(), out);
        bool good = code == std::errc{} && end == text.data() + text.size();
        if constexpr (std::is_same_v<N, Real>)
        {
            good = good && std::isfinite(out);
        }
        if (!good)
        {
            fail(std::string{"needs "} + what + ", not " + shown(text));
            return {};
        }
        return out;
    }

    // Every number that is left, or those before one of these words.
    std::vector<Real> numbers(std::initializer_list<std::string_view> until = {})
    {
        std::vector<Real> out;
        while (more() && std::find(until.begin(), until.end(), ahead()) == until.end())
        {
            out.push_back(number<Real>("a number"));
        }
        return out;
    }

    std::string text(const char* what)
    {
        if (!more() || rest_.front() != '"')
        {
            fail(std::string{"needs "} + what + " in quotes");
            return {};
        }
        std::string out;
        std::size_t i = 1;
        for (; i < rest_.size() && rest_[i] != '"'; ++i)
        {
            if (rest_[i] == '\\')
            {
                ++i;
                if (i == rest_.size() || (rest_[i] != '"' && rest_[i] != '\\'))
                {
                    fail("has a \\ that stands before neither \" nor \\");
                    return {};
                }
            }
            out += rest_[i];
        }
        if (i >= rest_.size())
        {
            fail(std::string{"has no closing quote after "} + what);
            return {};
        }
        rest_.remove_prefix(i + 1);
        if (!rest_.empty() && rest_.front() != ' ' && rest_.front() != '\t')
        {
            fail(std::string{"has no space after "} + what);
        }
        skip();
        return out;
    }

    std::string name(const char* what)
    {
        std::string out = text(what);
        if (const std::string wrong = name_error(out); !wrong.empty())
        {
            fail("has a name that cannot be used: " + wrong);
        }
        return out;
    }

    void end()
    {
        if (more())
        {
            fail("has more than it should, from " + shown(ahead()));
        }
    }

private:
    void skip() { rest_.remove_prefix(std::min(rest_.find_first_not_of(" \t"), rest_.size())); }

    std::string_view rest_;
    std::string error_;
};

// Everything that is known of a file while it is read.
class Reader
{
public:
    SceneRead read(std::istream& input);

private:
    void statement(std::string_view word, Line& line);
    void science(Line& line);
    void setting(Line& line);
    void finish_settings();
    Thing thing(Line& line);
    Shown shown_as(Line& line) const;
    void model(Line& line);
    void recipe(Line& line);
    void built(Line& line);
    void begin_text(std::string& text, const Recipe* same, Line& line);
    void text(Line& line);
    Id recipe_number(Line& line);
    void more_text(std::size_t bytes, Line& line);
    void change(Line& line);
    void check(Line& line);
    void once(std::string_view word, Line& line);
    void new_number(Id id, Line& line);
    std::optional<ObjectKind> kind_of(Id id, Line& line) const;
    void set(const Set& set, Line& line) const;
    void set(const SetSetting& set, Line& line) const;
    bool room(std::size_t count, std::size_t most, const char* what, Line& line) const;

    struct Given // a setting that the file has
    {
        std::string name;
        std::vector<std::string> values;
        std::size_t line{0};
    };

    SceneRead out_;
    Scene& scene_{out_.file.record.start};
    std::size_t number_{0}; // of the line being read
    std::size_t notes_{0};
    std::vector<Given> given_;
    std::set<std::string, std::less<>> said_; // the words that stand once in a file
    std::map<Id, ObjectKind> kinds_;          // of every object so far, those added by changes too
    std::set<std::uint64_t> printed_;
    std::optional<Id> last_id_;
    Id highest_{no_id};

    std::string* text_{nullptr}; // that the next lines of text belong to
    bool first_line_{false};     // of it
    std::size_t texts_{0};       // the bytes of all of them, a `same` counted in full
    std::set<Id> built_;         // the recipes that have said what they built
};

// Two names would leave one of them out when the file is saved again.
void Reader::once(std::string_view word, Line& line)
{
    if (!said_.emplace(word).second)
    {
        line.fail("is a second " + std::string{word} + ", and a file has one");
    }
}

// A number that is given to an object or a science here.
void Reader::new_number(Id id, Line& line)
{
    if (!line.error().empty())
    {
        return;
    }
    if (id == no_id)
    {
        line.fail("needs a number from 1 up");
    }
    else if (!out_.lines.emplace(id, number_).second)
    {
        line.fail("has the number of what is on line " + std::to_string(out_.lines.at(id)));
    }
    highest_ = std::max(highest_, id);
}

// What a change is about: an object that the file has above it.
std::optional<ObjectKind> Reader::kind_of(Id id, Line& line) const
{
    const auto known = kinds_.find(id);
    if (line.error().empty() && known == kinds_.end())
    {
        line.fail("is about an object that is not above it: " + std::to_string(id));
    }
    return line.error().empty() ? std::optional{known->second} : std::nullopt;
}

// A field or a setting that is not there is refused here and not in the run, where a
// change can come late or never.
void Reader::set(const Set& set, Line& line) const
{
    const std::optional<ObjectKind> kind = kind_of(set.id, line);
    if (!kind)
    {
        return;
    }
    const bool turns = scenario::field_of(*kind, "axisx").has_value();
    const std::optional<std::size_t> field = scenario::field_of(*kind, set.field);
    if (turns && (set.field == "axisx" || set.field == "angle"))
    {
        line.fail("sets the axis or the angle alone, and both are set together as turn");
    }
    else if (!field && !(turns && set.field == "turn"))
    {
        line.fail("sets a value this object does not have: " + shown(set.field));
    }
    else if (const std::size_t needed = field ? scenario::fields(*kind)[*field].count : 4;
             needed != set.values.size())
    {
        line.fail("needs " + std::to_string(needed) + (needed == 1 ? " value" : " values") +
                  ", and has " + std::to_string(set.values.size()));
    }
}

void Reader::set(const SetSetting& set, Line& line) const
{
    if (!line.error().empty())
    {
        return;
    }
    if (set.science == no_id || set.science != scene_.science.id)
    {
        line.fail("is for a science that is not above it");
        return;
    }
    const std::vector<scenario::Setting> known = scenario::settings(scene_.science.settings);
    const auto row = std::find_if(known.begin(), known.end(),
                                  [&](const scenario::Setting& s) { return s.name == set.name; });
    if (row == known.end())
    {
        line.fail("is a setting this version does not have: " + shown(set.name));
    }
    else if (row->values.size() != set.values.size())
    {
        line.fail("needs " + std::to_string(row->values.size()) +
                  (row->values.size() == 1 ? " value" : " values") + ", and has " +
                  std::to_string(set.values.size()));
    }
}

bool Reader::room(std::size_t count, std::size_t most, const char* what, Line& line) const
{
    if (count >= most)
    {
        line.fail("is one too many: a file has at most " + std::to_string(most) + ' ' + what);
    }
    return count < most;
}

void Reader::science(Line& line)
{
    if (!said_.emplace("science").second)
    {
        line.fail("is a second science, and this version runs one in a scene");
        return;
    }
    const Id id = line.number<Id>("the number of the science");
    const std::string_view word = line.word("its type");
    const auto type = std::find_if(sciences.begin(), sciences.end(),
                                   [&](ScenarioType t) { return word == scenario::type_name(t); });
    if (line.error().empty() && type == sciences.end())
    {
        line.fail("is a science this version does not have: " + shown(word));
        return;
    }
    if (line.error().empty())
    {
        scene_.science.settings.type = *type;
        scene_.science.id = id;
        scene_.science.name = line.name("its name");
        new_number(id, line);
    }
}

void Reader::setting(Line& line)
{
    const Id id = line.number<Id>("the number of a science");
    if (line.error().empty() && (id == no_id || id != scene_.science.id))
    {
        line.fail("is for a science that is not above it");
        return;
    }
    Given given{std::string{line.word("the name of a setting")}, {}, number_};
    while (line.more())
    {
        given.values.emplace_back(line.word("a value"));
    }
    if (!line.error().empty())
    {
        return;
    }
    const std::vector<scenario::Setting> known = scenario::settings(scene_.science.settings);
    const auto row = std::find_if(known.begin(), known.end(), [&](const scenario::Setting& s) {
        return s.name == given.name;
    });
    if (row == known.end())
    {
        line.fail("is a setting this version does not have: " + shown(given.name));
    }
    else if (row->values.size() != given.values.size())
    {
        line.fail("needs " + std::to_string(row->values.size()) +
                  (row->values.size() == 1 ? " value" : " values") + ", and has " +
                  std::to_string(given.values.size()));
    }
    else if (std::any_of(given_.begin(), given_.end(),
                         [&](const Given& g) { return g.name == given.name; }))
    {
        line.fail("gives the setting " + given.name + " a second time");
    }
    else
    {
        given_.push_back(std::move(given));
    }
}

// All the settings together, by the rules that the boxes of a screen go by.
void Reader::finish_settings()
{
    scenario::Scenario& base = scene_.science.settings;
    std::vector<scenario::Setting> wanted = scenario::settings(base);
    std::vector<std::size_t> lines(wanted.size(), 0);
    for (std::size_t i = 0; i < wanted.size(); ++i)
    {
        for (const Given& given : given_)
        {
            for (std::size_t v = 0; given.name == wanted[i].name && v < given.values.size(); ++v)
            {
                wanted[i].values[v].text = given.values[v];
                lines[i] = given.line;
            }
        }
    }
    const scenario::SettingsResult result = scenario::with_settings(base, wanted);
    if (!result.errors.empty())
    {
        const scenario::SettingError& first = result.errors.front();
        out_.error = "line " + std::to_string(lines[first.setting]) + ": " +
                     wanted[first.setting].name + " must be " + wanted[first.setting].rule;
    }
    else if (!result.error.empty())
    {
        out_.error = "the settings of the science: " + result.error;
    }
    else
    {
        base = result.scenario;
    }
}

// The number of a recipe, which may be gone.
Id Reader::recipe_number(Line& line)
{
    const Id id = line.number<Id>("the number of a recipe");
    if (line.error().empty() && (id == no_id || id > max_id))
    {
        line.fail("needs the number of a recipe, from 1 up");
    }
    if (line.error().empty())
    {
        highest_ = std::max(highest_, id);
    }
    return id;
}

// A short file can say `same` of a long text again and again, so this is asked before the
// text is there.
void Reader::more_text(std::size_t bytes, Line& line)
{
    texts_ += bytes;
    if (texts_ > max_scene_text)
    {
        line.fail("is too much: the recipes and what they built can have at most " +
                  std::to_string(max_scene_text) + " bytes of text");
    }
}

// What follows is a text: the word same, or the lines below.
void Reader::begin_text(std::string& text, const Recipe* same, Line& line)
{
    if (line.ahead() != "same")
    {
        text_ = &text;
        first_line_ = true;
        return;
    }
    line.word("same");
    if (same == nullptr)
    {
        line.fail("is the same as a recipe that is not above it");
        return;
    }
    more_text(same->text.size(), line);
    if (line.error().empty())
    {
        text = same->text;
    }
}

void Reader::recipe(Line& line)
{
    Recipe out;
    out.id = line.number<Id>("the number of the recipe");
    out.kind = line.word("its kind");
    out.name = line.name("its name");
    if (line.error().empty())
    {
        for (const Problem& problem : problems(out))
        {
            line.fail("is a recipe that cannot be used: " + problem.reason);
        }
    }
    new_number(out.id, line);
    if (line.error().empty())
    {
        scene_.recipes.push_back(std::move(out));
        text_ = &scene_.recipes.back().text;
        first_line_ = true;
    }
}

void Reader::built(Line& line)
{
    const Id id = recipe_number(line);
    const auto at = std::find_if(scene_.recipes.begin(), scene_.recipes.end(),
                                 [&](const Recipe& r) { return r.id == id; });
    if (line.error().empty() && at == scene_.recipes.end())
    {
        line.fail("is about a recipe that is not above it: " + std::to_string(id));
    }
    if (line.error().empty() && !built_.insert(id).second)
    {
        line.fail("says a second time what this recipe built");
    }
    if (line.error().empty())
    {
        begin_text(at->built, &*at, line);
    }
}

// One line of the text above it.
void Reader::text(Line& line)
{
    const std::string more = line.text("the line of the text");
    if (text_ == nullptr)
    {
        line.fail("belongs to no recipe and nothing that was built above it");
    }
    if (const std::string wrong = text_error(more); !wrong.empty())
    {
        line.fail("has a text that cannot be used: " + wrong);
    }
    const std::size_t bytes = more.size() + (first_line_ ? 0 : 1);
    if (line.error().empty() && text_->size() + bytes > max_recipe_text)
    {
        line.fail("is too much: a text can have at most " + std::to_string(max_recipe_text) +
                  " bytes");
    }
    more_text(bytes, line);
    if (line.error().empty())
    {
        *text_ += first_line_ ? more : '\n' + more;
        first_line_ = false;
    }
}

// A model from a file. The kind of it comes first, since a later version can have others.
void Reader::model(Line& line)
{
    ModelFile out;
    out.id = line.number<Id>("the number of the model");
    if (const std::string_view kind = line.word("its kind");
        line.error().empty() && kind != "glb")
    {
        line.fail("is a kind of model this version does not have: " + shown(kind));
    }
    out.name = line.name("its name");
    out.file = line.text("the name of its file");
    out.hash = line.word("the SHA-256 of its file");
    out.bytes = line.number<std::uint64_t>("how many bytes its file has");
    out.scale = line.number<Real>("its scale");
    out.credit = line.text("its credit");
    if (line.error().empty())
    {
        for (const Problem& problem : problems(out))
        {
            line.fail("is a model that cannot be used: " + problem.reason);
        }
    }
    new_number(out.id, line);
    if (line.error().empty())
    {
        scene_.models.push_back(std::move(out));
    }
}

// The model that an object is drawn as, after the word shown.
Shown Reader::shown_as(Line& line) const
{
    Shown out;
    line.word("the word shown");
    out.model = line.number<Id>("the number of a model");
    if (line.error().empty() && find_model(scene_, out.model) == nullptr)
    {
        line.fail("is drawn as a model that is not above it: " + std::to_string(out.model));
    }
    const auto need = [&](const char* word) {
        if (line.word(word) != word)
        {
            line.fail(std::string{"needs the word "} + word);
        }
    };
    need("at");
    out.at.x = line.number<Real>("three numbers");
    out.at.y = line.number<Real>("three numbers");
    out.at.z = line.number<Real>("three numbers");
    need("axes");
    out.turn.w = line.number<Real>("four numbers");
    out.turn.v.x = line.number<Real>("four numbers");
    out.turn.v.y = line.number<Real>("four numbers");
    out.turn.v.z = line.number<Real>("four numbers");
    if (line.more())
    {
        need("parts");
        do
        {
            out.parts.push_back(line.number<std::uint32_t>("the number of a part"));
        } while (line.more());
    }
    return out;
}

Thing Reader::thing(Line& line)
{
    Thing out;
    out.id = line.number<Id>("the number of the object");
    if (line.word("the word in") != "in")
    {
        line.fail("needs the word in and the number of a science");
    }
    const Id science = line.number<Id>("the number of a science");
    if (line.error().empty() && (science == no_id || science != scene_.science.id))
    {
        line.fail("is in a science that is not above it");
    }
    const std::string_view word = line.word("its kind");
    const auto kind = std::find_if(kind_words.begin(), kind_words.end(),
                                   [&](const KindWord& k) { return word == k.word; });
    if (line.error().empty() && kind == kind_words.end())
    {
        line.fail("is a kind of object this version does not have: " + shown(word));
    }
    out.name = line.name("its name");
    if (line.error().empty())
    {
        out.object.kind = kind->kind;
        out.object.values = line.numbers({"from", "shown"});
        const std::size_t needed = value_count(out.object.kind);
        if (line.error().empty() && out.object.values.size() != needed)
        {
            line.fail("needs " + std::to_string(needed) + " numbers after the name, and has " +
                      std::to_string(out.object.values.size()));
        }
        if (line.ahead() == "from")
        {
            line.word("from");
            out.origin.recipe = recipe_number(line);
            out.origin.item = line.name("its name in the recipe");
        }
        if (line.ahead() == "shown")
        {
            out.shown = shown_as(line);
            if (const std::string wrong = shown_error(out, scene_); !wrong.empty())
            {
                line.fail(wrong);
            }
        }
        new_number(out.id, line);
        kinds_.emplace(out.id, out.object.kind);
    }
    return out;
}

void Reader::change(Line& line)
{
    TimedChange timed;
    timed.tick = line.number<std::uint64_t>("the step");
    timed.group = line.number<std::uint64_t>("the number of its group");
    const std::string_view word = line.word("what is changed");
    if (word == "add")
    {
        timed.change = Add{thing(line)};
    }
    else if (word == "remove")
    {
        const Id id = line.number<Id>("the number of an object");
        kind_of(id, line);
        timed.change = Remove{id};
    }
    else if (word == "set")
    {
        Set set{line.number<Id>("the number of an object"), {}, {}};
        set.field = line.plain_word("the name of a value");
        set.values = line.numbers();
        this->set(set, line);
        timed.change = std::move(set);
    }
    else if (word == "name")
    {
        SetName named{line.number<Id>("the number of an object"), {}};
        if (named.id == no_id || named.id != scene_.science.id)
        {
            kind_of(named.id, line);
        }
        named.name = line.name("the name");
        timed.change = std::move(named);
    }
    else if (word == "setting")
    {
        SetSetting setting{line.number<Id>("the number of a science"), {}, {}};
        setting.name = line.plain_word("the name of a setting");
        setting.values = line.numbers();
        set(setting, line);
        timed.change = std::move(setting);
    }
    else if (word == "push")
    {
        const auto vector = [&] {
            math::Vec3 v;
            v.x = line.number<Real>("three numbers");
            v.y = line.number<Real>("three numbers");
            v.z = line.number<Real>("three numbers");
            return v;
        };
        Push push{line.number<Id>("the number of an object"), vector(), {}};
        if (line.more() && line.ahead() == "at")
        {
            line.word("at");
            push.at = vector();
        }
        if (const std::optional<ObjectKind> kind = kind_of(push.id, line);
            kind && (scenario::entity_kind(*kind) != scenario::EntityKind::Body ||
                     *kind == ObjectKind::Tank || *kind == ObjectKind::Junction ||
                     *kind == ObjectKind::Lake))
        {
            line.fail("pushes what has no mass");
        }
        timed.change = push;
    }
    else if (word == "pour")
    {
        Pour pour{line.number<Id>("the number of a tank"), Real{0}};
        pour.volume = line.number<Real>("how much is poured");
        if (const std::optional<ObjectKind> kind = kind_of(pour.id, line);
            kind && *kind != ObjectKind::Tank)
        {
            line.fail("pours into what is not a tank");
        }
        timed.change = pour;
    }
    else if (word == "build")
    {
        timed.change = Build{recipe_number(line), {}};
    }
    else
    {
        line.fail("is a change this version does not have: " + shown(word));
    }
    std::vector<TimedChange>& changes = out_.file.record.changes;
    if (!changes.empty() &&
        (timed.tick < changes.back().tick || timed.group < changes.back().group))
    {
        line.fail("belongs before the change above it");
    }
    if (static_cast<double>(changes.size() + 1) * static_cast<double>(kinds_.size()) > max_copies)
    {
        line.fail("is one change too many for so many objects");
    }
    if (line.error().empty())
    {
        changes.push_back(std::move(timed));
        if (Build* const build = std::get_if<Build>(&changes.back().change))
        {
            begin_text(build->text, find_recipe(scene_, build->recipe), line);
        }
    }
}

void Reader::check(Line& line)
{
    Check check;
    check.tick = line.number<std::uint64_t>("the step");
    if (!line.ahead().empty() && line.ahead().front() >= '0' && line.ahead().front() <= '9')
    {
        check.id = line.number<Id>("the number of an object");
        if (line.error().empty() && check.id == no_id)
        {
            line.fail("needs the number of an object, from 1 up");
        }
    }
    check.quantity = line.plain_word("the name of a quantity");
    check.value = line.number<Real>("the value");
    if (line.word("the word tol") != "tol")
    {
        line.fail("needs the word tol and how far off the value may be");
    }
    check.tolerance = line.number<Real>("how far off the value may be");
    if (check.tolerance < Real{0})
    {
        line.fail("needs a tolerance of 0 or more");
    }
    out_.file.checks.push_back(std::move(check));
}

void Reader::statement(std::string_view word, Line& line)
{
    SceneFile& file = out_.file;
    if (word != "text")
    {
        text_ = nullptr;
    }
    if (word == "name" || word == "units" || word == "last_id" || word == "stood_at")
    {
        once(word, line);
    }
    if (word == "name")
    {
        scene_.name = line.name("the name");
    }
    else if (word == "note" && room(notes_, max_others, "lines of notes", line))
    {
        scene_.notes += (notes_++ == 0 ? "" : "\n") + line.text("the note");
    }
    else if (word == "units")
    {
        const std::string_view units = line.word("SI or none");
        scene_.units = units == "SI" ? Units::SI : Units::None;
        if (units != "SI" && units != "none")
        {
            line.fail("has units this version does not know: " + shown(units));
        }
    }
    else if (word == "last_id")
    {
        last_id_ = line.number<Id>("a number");
    }
    else if (word == "science")
    {
        science(line);
    }
    else if (word == "setting")
    {
        setting(line);
    }
    else if (word == "recipe" && room(scene_.recipes.size(), max_recipes, "recipes", line))
    {
        recipe(line);
    }
    else if (word == "built")
    {
        built(line);
    }
    else if (word == "model" && room(scene_.models.size(), max_models, "models", line))
    {
        model(line);
    }
    else if (word == "text")
    {
        text(line);
    }
    else if (word == "object" && room(scene_.things.size(), max_things, "objects", line))
    {
        scene_.things.push_back(thing(line));
    }
    else if (word == "change" && room(file.record.changes.size(), max_changes, "changes", line))
    {
        change(line);
    }
    else if (word == "stood_at")
    {
        file.tick = line.number<std::uint64_t>("a step");
    }
    else if (word == "print" && room(file.prints.size(), max_others, "prints", line))
    {
        const auto tick = line.number<std::uint64_t>("a step");
        file.prints.push_back({tick, line.number<std::uint64_t>("a print")});
        if (tick == 0)
        {
            line.fail("needs a step from 1 up, as the file holds the start itself");
        }
        if (!printed_.insert(tick).second)
        {
            line.fail("is a second print of step " + std::to_string(tick));
        }
    }
    else if (word == "check" && room(file.checks.size(), max_others, "checks", line))
    {
        check(line);
    }
    else
    {
        line.fail("has a word this version does not know: " + shown(word));
    }
    line.end();
}

SceneRead Reader::read(std::istream& input)
{
    scene_.units = Units::None; // a file says so when it has them
    const auto stop = [&](const std::string& reason) {
        out_.error = "line " + std::to_string(number_) + ": " + reason;
        return std::move(out_);
    };
    std::string text;
    bool begun = false;
    while (true)
    {
        // At most max_line characters, so that one line cannot take all memory.
        text.clear();
        char c{};
        bool any = false;
        while (input.get(c) && c != '\n')
        {
            any = true;
            if (text.size() == max_line)
            {
                ++number_;
                return stop("is longer than " + std::to_string(max_line) + " characters");
            }
            text += c;
        }
        if (!any && !input)
        {
            break;
        }
        ++number_;
        if (number_ == 1 && text.starts_with("\xEF\xBB\xBF"))
        {
            text.erase(0, 3); // some editors put a byte-order mark there
        }
        if (text.ends_with('\r'))
        {
            text.pop_back();
        }
        Line line{text};
        if (!line.more() || line.ahead().starts_with('#'))
        {
            continue;
        }
        if (std::any_of(text.begin(), text.end(), is_control))
        {
            return stop("has a control character");
        }
        const std::string_view word = line.word("a word");
        if (!begun)
        {
            if (word != first_word)
            {
                return stop("is not the start of a scene file, which is " +
                            std::string{first_word} + ' ' + std::to_string(version));
            }
            if (const int format = line.number<int>("the number of the format");
                line.error().empty() && format != version)
            {
                line.fail("the file has format " + std::to_string(format) +
                          ", and this version reads format " + std::to_string(version));
            }
            line.end();
            begun = true;
        }
        else
        {
            statement(word, line);
        }
        if (!line.error().empty())
        {
            return stop(line.error());
        }
    }
    if (input.bad())
    {
        out_.error = "the file could not be read to its end";
    }
    else if (!begun)
    {
        out_.error = "the file is empty";
    }
    else if (scene_.science.id == no_id)
    {
        out_.error = "the file has no science";
    }
    else
    {
        finish_settings();
        scene_.last_id = last_id_.value_or(highest_);
    }
    return std::move(out_);
}

// "Angular momentum (world)" and "X": angular_momentum_x.
std::string row_name(std::string_view label, std::string_view axis)
{
    std::string out;
    bool apart = false;
    const auto add = [&](std::string_view text) {
        int brackets = 0;
        for (const char c : text)
        {
            brackets += c == '(' ? 1 : 0;
            const bool letter = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                                (c >= '0' && c <= '9');
            if (letter && brackets == 0)
            {
                out += apart && !out.empty() ? "_" : "";
                out += c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
                apart = false;
            }
            else
            {
                apart = true;
            }
            brackets -= c == ')' && brackets > 0 ? 1 : 0;
        }
        apart = true;
    };
    add(label);
    add(axis);
    return out;
}

template <class Visit>
void visit_numbers(const Worlds& worlds, const Names& names, Id id, const Visit& visit)
{
    for (const scenario::Quantity& row :
         id == no_id ? worlds.readouts(names) : worlds.inspect(id, names))
    {
        for (const scenario::Component& part : row.components)
        {
            visit(row_name(row.label, part.axis), part.value);
        }
    }
}
} // namespace

std::vector<ModelFile> models_in_use(const Record& record)
{
    std::set<Id> used;
    for (const Thing& thing : record.start.things)
    {
        used.insert(thing.shown.model);
    }
    for (const TimedChange& change : record.changes)
    {
        if (const Add* const add = std::get_if<Add>(&change.change))
        {
            used.insert(add->thing.shown.model);
        }
    }
    std::vector<ModelFile> out;
    std::copy_if(record.start.models.begin(), record.start.models.end(), std::back_inserter(out),
                 [&](const ModelFile& model) { return used.contains(model.id); });
    return out;
}

std::string write_scene(const SceneFile& file)
{
    const Scene& scene = file.record.start;
    const Id science = scene.science.id;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << first_word << ' ' << version << "\nname";
    put_text(out, scene.name);
    const bool noted = !scene.notes.empty() && scene.notes != "\r";
    for (std::string_view notes = scene.notes; noted;)
    {
        const std::size_t end = notes.find('\n');
        out << "\nnote";
        std::string_view line = notes.substr(0, end);
        line.remove_suffix(line.ends_with('\r') ? 1 : 0); // a line end of Windows
        put_text(out, line);
        if (end == std::string_view::npos)
        {
            break;
        }
        notes.remove_prefix(end + 1);
    }
    out << "\nunits " << (scene.units == Units::SI ? "SI" : "none");
    out << "\nlast_id " << scene.last_id;

    out << "\n\nscience " << science << ' ' << scenario::type_name(scene.science.settings.type);
    put_text(out, scene.science.name);
    for (const scenario::Setting& row : scenario::settings(scene.science.settings))
    {
        out << "\nsetting " << science << ' ' << row.name;
        for (const scenario::SettingValue& value : row.values)
        {
            out << ' ' << value.text;
        }
    }
    out << '\n';
    for (const Recipe& recipe : scene.recipes)
    {
        out << "\nrecipe " << recipe.id << ' ' << recipe.kind;
        put_text(out, recipe.name);
        put_lines(out, recipe.text);
        if (!recipe.built.empty())
        {
            out << "\nbuilt " << recipe.id;
            put_built(out, recipe.built, &recipe);
        }
    }
    out << (scene.recipes.empty() ? "" : "\n");
    const std::vector<ModelFile> models = models_in_use(file.record);
    for (const ModelFile& model : models)
    {
        put_model(out, model);
    }
    out << (models.empty() ? "" : "\n");
    for (const Thing& thing : scene.things)
    {
        out << "\nobject";
        put_thing(out, thing, science);
    }
    out << '\n';
    for (const TimedChange& change : file.record.changes)
    {
        out << "\nchange " << change.tick << ' ' << change.group;
        put_change(out, change.change, scene);
    }
    out << "\nstood_at " << file.tick;
    for (const Print& print : file.prints)
    {
        out << "\nprint " << print.tick << ' ' << print.bits;
    }
    for (const Check& check : file.checks)
    {
        out << "\ncheck " << check.tick << ' ';
        if (check.id != no_id)
        {
            out << check.id << ' ';
        }
        out << check.quantity;
        put(out, std::array{check.value});
        out << " tol";
        put(out, std::array{check.tolerance});
    }
    out << '\n';
    return std::move(out).str();
}

SceneRead read_scene(std::istream& input) { return Reader{}.read(input); }

OpenedScene open_scene(std::istream& input)
{
    OpenedScene out;
    SceneRead read = read_scene(input);
    if (!read.ok())
    {
        out.errors.push_back(std::move(read.error));
        return out;
    }
    Timeline::Begun begun = Timeline::begin(read.file.record);
    for (const Problem& problem : begun.problems)
    {
        const auto line = read.lines.find(problem.id);
        if (out.errors.size() < max_errors)
        {
            out.errors.push_back(
                (line == read.lines.end() ? "" : "line " + std::to_string(line->second) + ": ") +
                describe(problem));
        }
    }
    out.file = std::move(read.file);
    out.run = std::move(begun.run);
    if (out.run)
    {
        out.run->expect(out.file.prints);
    }
    return out;
}

OpenedScene open_scene_file(const std::string& path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
    {
        OpenedScene out;
        out.errors.push_back("the file could not be opened");
        return out;
    }
    return open_scene(input);
}

bool is_scene_file(const std::string& path)
{
    if (path.ends_with(".mscene"))
    {
        return true;
    }
    // What comes through a pipe can be read once, and then it is the parser's.
    std::error_code ignored;
    if (!std::filesystem::is_regular_file(path, ignored))
    {
        return false;
    }
    // Comments may stand above the first statement, as they do in a scenario file.
    std::ifstream input(path, std::ios::binary);
    std::string start(max_line, '\0');
    input.read(start.data(), static_cast<std::streamsize>(start.size()));
    std::string_view text{start.data(), static_cast<std::size_t>(input.gcount())};
    if (text.starts_with("\xEF\xBB\xBF"))
    {
        text.remove_prefix(3);
    }
    while (true)
    {
        text.remove_prefix(std::min(text.find_first_not_of(" \t\r\n"), text.size()));
        if (!text.starts_with('#'))
        {
            return text.starts_with(first_word);
        }
        text.remove_prefix(std::min(text.find('\n'), text.size()));
    }
}

SceneFile to_file(const Timeline& run, std::vector<Check> checks)
{
    return {run.record(), run.tick(), run.prints(), std::move(checks)};
}

std::string save_scene(const std::string& path, const SceneFile& file, bool replace)
{
    if (const std::string wrong = name_error(file.record.start.name); !wrong.empty())
    {
        return "the scene cannot be saved under its name: " + wrong;
    }
    const std::string text = write_scene(file);
    std::istringstream input(text);
    const OpenedScene back = open_scene(input);
    if (!back.run)
    {
        return "the scene cannot be written so that it can be opened again: " +
               back.errors.front();
    }
    if (write_scene(back.file) != text)
    {
        return "the scene would not be the same when it is opened again";
    }
    return scenario::save_text(path, text, replace);
}

std::vector<std::optional<Real>> measure(const Worlds& worlds, const Names& names, Id id,
                                         const std::vector<std::string>& quantities)
{
    std::vector<std::optional<Real>> out(quantities.size());
    visit_numbers(worlds, names, id, [&](const std::string& name, Real value) {
        for (std::size_t i = 0; i < quantities.size(); ++i)
        {
            if (!out[i] && name == quantities[i])
            {
                out[i] = value;
            }
        }
    });
    return out;
}

std::optional<Real> measure(const Timeline& run, Id id, const std::string& quantity)
{
    return measure(run.worlds(), run.names(), id, {quantity}).front();
}

std::vector<std::string> measurable(const Timeline& run, Id id)
{
    std::vector<std::string> out;
    visit_numbers(run.worlds(), run.names(), id, [&](const std::string& name, Real) { out.push_back(name); });
    return out;
}

CheckResult check_now(const Timeline& run, const Check& check)
{
    const std::optional<Real> value = measure(run, check.id, check.quantity);
    return {value, value && std::abs(*value - check.value) <= check.tolerance};
}
} // namespace malloy::scene
