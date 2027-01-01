#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/quantity.hpp>

#include "run.hpp"

// The values the panels show (docs/11, section 6.2): one consistent set from
// one tick, read from the world at most ten times a second while it runs, and
// at once whenever something a person did, or the end of the run, changed what
// is there to read.
namespace viewer
{
template <typename World>
class Shown
{
public:
    using Entity = malloy::scenario::Entity;
    using Rows = std::vector<malloy::scenario::Quantity>;

    static constexpr double interval = 0.1; // wall-clock seconds

    // Call once a frame. True when the rows were read again.
    bool refresh(const Run<World>& run, const std::optional<Entity>& selection, double now)
    {
        const RunState state = run.state();
        const bool moved = run.tick() != tick_;
        // `now` can be before the last reading only if the clock is not one; the
        // reading is then due, never stuck.
        const bool in_time = now - read_at_ >= interval || now < read_at_;
        const bool due = !read_ || state != state_ || selection != selection_ ||
                         (moved && (state != RunState::Running || in_time));
        if (!due)
        {
            return false;
        }
        read_ = true;
        state_ = state;
        selection_ = selection;
        tick_ = run.tick();
        read_at_ = now;
        readouts_ = malloy::scenario::quantities(run.readout());
        if (tick_ == 0)
        {
            start_ = readouts_;
        }
        changes_ = start_.empty() ? std::vector<std::string>{}
                                  : malloy::scenario::changes(start_, readouts_);
        if constexpr (std::is_same_v<World, malloy::particles::ParticleWorld3D>)
        {
            walls_ = malloy::scenario::wall_impulses(run.world());
        }
        selected_ = selection ? malloy::scenario::inspect(run.world(), *selection) : Rows{};
        return true;
    }

    std::uint64_t tick() const { return tick_; }
    const Rows& readouts() const { return readouts_; }
    // How far each readout is from its value at tick 0, in words; empty when
    // tick 0 was never read.
    const std::vector<std::string>& changes() const { return changes_; }
    const Rows& walls() const { return walls_; } // particles3d only
    const Rows& selected() const { return selected_; }

private:
    bool read_{false};
    RunState state_{RunState::Ready};
    std::optional<Entity> selection_;
    std::uint64_t tick_{0};
    double read_at_{0.0};
    Rows start_; // the readouts at tick 0
    Rows readouts_;
    std::vector<std::string> changes_;
    Rows walls_;
    Rows selected_;
};
} // namespace viewer
