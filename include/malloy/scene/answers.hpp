#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <malloy/scenario/quantity.hpp>
#include <malloy/scene/worlds.hpp>

// What theory says about a run, beside what the run has (docs/11, section 6.8): an energy
// that cannot change, the exact path of two bodies, the pressure of a gas. Each holds for a
// world that is left alone, so the answers begin at a moment after which nobody changed
// anything, and say nothing where no theory covers the scene.
namespace malloy::scene
{
class Timeline;

struct Answer
{
    std::string label;   // "Angular momentum"
    std::string reason;  // why it is known, in a sentence
    std::string channel; // its name in a History: the readout's where it is one
    scenario::Dimension dimension{};
    Real measured{0.0};
    Real known{0.0};
    Real chance{0.0};    // how far apart they may be when all is well; 0 when it is exact
    bool at_most{false}; // the known one is a limit: what is lost does not come back
    Real size{0.0};      // of the numbers that the two are made of, which may cancel out
    Real whole{0.0};     // what a percentage is of, where the known one runs down to 0

    Real apart() const { return measured - known; }
    // Whether chance can still do as much as there is, so that nothing can be compared yet.
    bool too_early() const { return chance > Real{0} && chance >= (known < 0 ? -known : known); }
};

// A state of a run with its readouts, which cost as much as a step and are there already.
struct Moment
{
    const Worlds& worlds;
    const std::vector<scenario::Quantity>& readouts; // Worlds::readouts() of it
};

// The answers for a run that went from one state to the other without a hand on it. The two
// hold the same objects with the same settings.
std::vector<Answer> known_answers(const Moment& from, const Moment& to);

// What there is to record of single things beside the readouts: how deep the water in each tank
// is and what flows in each pipe, of the first `most_lines` tanks and as many pipes. None of it
// costs a step, and there is nothing of the other sciences.
inline constexpr std::size_t most_lines = 60;
std::vector<scenario::Quantity> of_things(const Worlds& worlds);
// Such a row goes by the Id of its thing, "#2: Water depth", since a name can change on the way.
// This is what a person reads, "Barrel: Water depth", also of a known or an apart channel. Where
// another thing is called the same it is "Barrel (Tank 2): Water depth". Any other channel is as
// it was.
std::string channel_name(const std::string& channel, const Timeline& run);

// How far apart the two are, in words: "0", "rounding", "too early", "within chance", "below it",
// "+0.0012 %" of the known one (or of its whole), or the difference itself where that is next to nothing.
std::string apart_text(const Answer& answer);

// How far apart two recorded channels ever were, by the one of how far apart they are. 0 when
// that was nothing but rounding.
Real farthest(const std::vector<Real>& apart);

// The readouts for a History, with a row for each answer's known value, one for its measured
// value where no readout is that, and one for how far apart they are where the known one is
// exact: 0 where that is only rounding.
std::vector<scenario::Quantity> with_answers(std::vector<scenario::Quantity> readouts,
                                             const std::vector<Answer>& answers);
std::string known_channel(const std::string& channel); // "Total energy, known"
std::string apart_channel(const std::string& channel); // "Total energy, apart"
bool beside_another(const std::string& channel); // whether it is one of these two

// How many balls of a gas have each speed, counted again and again on the way, beside the
// curve that they settle to. For the gases whose pressure is known, and no others.
class SpeedRecord
{
public:
    SpeedRecord() = default;
    explicit SpeedRecord(const Worlds& from);

    bool counts() const { return top_ > Real{0}; } // whether there is anything to count
    // Ticks not after the last one are passed over, as by a History.
    void record(std::uint64_t tick, const Worlds& worlds);
    void forget_after(std::uint64_t tick);

    struct Spread
    {
        Real width{0.0};             // of a bar
        std::vector<Real> measured;  // the share of the balls in each bar, from speed 0 up
        std::vector<Real> known;     // the share that the curve has in a bar whose middle is
                                     // there: `finer` of them to a bar, and one at the end
        std::uint64_t first{0};      // the steps that were counted
        std::uint64_t last{0};
    };
    static constexpr std::size_t bars = 24;
    static constexpr std::size_t finer = 4;

    // What was counted up to a step: in the later two thirds of the time until then, since
    // balls that begin alike need some of it to spread out. Nothing before the first count.
    std::optional<Spread> at(std::uint64_t tick) const;

private:
    struct Count
    {
        std::uint64_t tick{0};
        std::vector<std::size_t> balls;
    };
    static constexpr std::size_t most = 2048; // then every other one is dropped

    Real top_{0.0};
    Real mass_{0.0};
    Real temperature_{0.0};
    std::vector<Count> counts_;
};
} // namespace malloy::scene
