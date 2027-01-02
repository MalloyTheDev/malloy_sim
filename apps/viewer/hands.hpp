#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/scene/sizes.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/view3d/handles.hpp>
#include <malloy/view3d/pick.hpp>

#include "playback.hpp"

// Moving, turning, throwing and sizing a thing with the mouse (docs/11, section 7.3). Time stands
// still while a hand is on a handle, and the thing is shown where it would be, in a copy of
// the worlds. Letting go makes one change of the run, and Esc none. No window and no toolkit.
namespace viewer
{
enum class Tool
{
    Select,
    Move,
    Turn,
    Throw,
    Size,
};

// What a hand does on a handle in one frame.
struct Grip
{
    enum class Act
    {
        Take,
        Hold,
        LetGo,
        Cancel,
    };
    Act act{Act::Hold};
    malloy::view3d::Handle part{malloy::view3d::Handle::None}; // for Take
    malloy::math::Vec2 at{};                                   // the pointer, in NDC
    bool in_steps{false};
};

// What the tool draws over the world.
struct ToolMarks
{
    std::vector<malloy::view3d::HandleShape> handles;
    std::vector<std::vector<malloy::math::Vec2>> path; // where it will go
    malloy::view3d::PickView view{};                   // which they were made for
    malloy::view3d::Handle held{malloy::view3d::Handle::None};
    std::string words; // what the hand has come to, or why it cannot
    bool refused{false};
};

class Hands
{
public:
    // The scene, seen as it was last drawn. Returns what to change, as one group, when the hand
    // let go, or nothing.
    std::vector<malloy::scene::Change> take(const Grip& grip, Tool tool, const Playback& run,
                                              malloy::scene::Id id,
                                              const malloy::view3d::PickView& view);
    bool holding() const { return held_.has_value(); }
    // What to draw: the run, or the copy in which the thing is where the hand has it.
    const malloy::scene::Worlds& shown(const Playback& run) const
    {
        return held_ && held_->worlds ? *held_->worlds : run.worlds();
    }
    ToolMarks marks(Tool tool, const Playback& run, malloy::scene::Id id,
                    const malloy::view3d::PickView& view) const;
    // Works out more of the way that a thrown thing will take, for as many real seconds as
    // `budget` says, or all of it with none. Only while time stands still.
    void look_ahead(Tool tool, const Playback& run, malloy::scene::Id id,
                    std::optional<double> budget);

private:
    struct Held
    {
        Tool tool{Tool::Move};
        std::uint64_t version{0}; // of the run
        std::uint64_t tick{0};
        malloy::view3d::Handle part{malloy::view3d::Handle::None};
        malloy::view3d::PickView view{};
        malloy::math::Vec2 from{};
        malloy::math::Vec2 last{};
        malloy::scene::Motion start{};
        malloy::math::Vec3 beside{}; // where it is drawn, from where it is
        malloy::scenario::AxisAngle turn{}; // at the start
        malloy::math::Real arrow_time{1.0};
        malloy::math::Real turned{0.0};
        malloy::math::Vec3 place{};    // it has been moved to, or the tip of the arrow
        malloy::math::Real amount{0.0}; // turned or thrown, for a person to read
        malloy::scene::Size size{};         // at the start, with the sides that were shown
        std::array<malloy::math::Real, 3> outward{}; // of each side, 1 or -1
        malloy::math::Vec3 corner{}; // where the ring is, as parts of the way to each side
        std::vector<malloy::scene::Change> changes; // what letting go makes
        std::optional<malloy::scene::Worlds> worlds;
        std::string refusal;
    };
    void move(const Grip& grip, const Playback& run, malloy::scene::Id id);
    // What a hand on a side or on the ring comes to, or nothing when that is no size.
    std::optional<std::vector<malloy::scene::Change>> resize(const Grip& grip,
                                                             malloy::scene::Id id,
                                                             malloy::math::Real& amount) const;

    // What a path was worked out from. With another one it begins again.
    struct Basis
    {
        std::uint64_t version{0};
        std::uint64_t tick{0};
        malloy::scene::Id id{malloy::scene::no_id};
        int speed{0};
        std::vector<malloy::scene::Change> changes;
        bool operator==(const Basis&) const = default;
    };
    std::optional<Held> held_;
    Basis basis_;
    std::optional<malloy::scene::Forecast> ahead_;
};
} // namespace viewer
