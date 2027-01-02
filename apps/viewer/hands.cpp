#include "hands.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <utility>
#include <variant>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/view3d/road.hpp>

namespace viewer
{
namespace run_layer = malloy::scenario;
namespace scene = malloy::scene;
namespace view3d = malloy::view3d;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;
using view3d::Handle;

namespace
{
constexpr Real turn_step = std::numbers::pi_v<Real> / 12.0; // 15 degrees
constexpr Real finest_turn = std::numbers::pi_v<Real> / 1800.0;
constexpr Real finer = 0.01;      // of a handy step: what a hand can aim at
constexpr double watching = 20.0; // seconds of it that a path shows
constexpr std::uint64_t most_steps = 200000;

// How much time the arrow of a throw stands for: one second of watching, or half of that
// and half again for a thing so fast that the tip would be out of sight.
Real arrow_time(const Playback& run, const scene::Motion& now, const view3d::PickView& view)
{
    Real time = std::ldexp(Real{1}, run.speed_exponent());
    for (int i = 0; i < 20; ++i)
    {
        const Vec3 tip =
            view3d::project(view.camera, view.aspect, scene::straight_on(now, time));
        if (tip.z >= view.camera.near_plane && std::abs(tip.x) < 0.85 && std::abs(tip.y) < 0.85)
        {
            return time;
        }
        time *= Real{0.5};
    }
    return std::ldexp(Real{1}, run.speed_exponent());
}

std::optional<run_layer::AxisAngle> turn_of(const scene::Worlds& worlds, scene::Id id)
{
    const std::optional<run_layer::Object> object = worlds.object(id);
    if (!object)
    {
        return std::nullopt;
    }
    const auto axis = run_layer::values_of(*object, "axisx");
    const auto angle = run_layer::values_of(*object, "angle");
    if (axis.size() != 3 || angle.size() != 1)
    {
        return std::nullopt; // a point, or a ball of a gas
    }
    return run_layer::AxisAngle{Vec3{axis[0], axis[1], axis[2]}, angle[0]};
}

// A number in round steps. One that the hand has not moved by half a step stays as it was.
Real rounded(Real moved_by, Real aim, Real value, Real step, Real before)
{
    return view3d::in_steps(moved_by, aim) == Real{0} ? before : view3d::in_steps(value, step);
}

// A car keeps to its road, and the picture has it in a lane and standing on its wheels.
const malloy::cars::CarWorld* road_of(const scene::Worlds& worlds)
{
    return worlds.cars();
}

Vec3 beside(const scene::Worlds& worlds, scene::Id id, const scene::Motion& now)
{
    const auto* const road = road_of(worlds);
    const std::optional<run_layer::Entity> seat = worlds.seat(id);
    return road != nullptr && seat ? view3d::car_center(*road, seat->index) - now.position : Vec3{};
}

// The one number a change sets.
Real& value_of(scene::Change& change)
{
    return std::get<scene::Set>(change).values.front();
}

bool same(const Vec2& a, const Vec2& b)
{
    return a.x == b.x && a.y == b.y;
}
} // namespace

std::optional<scene::Change> Hands::take(const Grip& grip, Tool tool, const Playback& run,
                                         scene::Id id, const view3d::PickView& view)
{
    if (grip.act == Grip::Act::Take)
    {
        held_.reset();
        const std::optional<scene::Motion> now = scene::motion_of(run.worlds(), id);
        const std::optional<run_layer::AxisAngle> turn = turn_of(run.worlds(), id);
        if (!now || tool == Tool::Select || grip.part == Handle::None ||
            (tool == Tool::Turn && !turn))
        {
            return std::nullopt;
        }
        Held held;
        held.tool = tool;
        held.version = run.version();
        held.tick = run.tick();
        held.part = grip.part;
        held.view = view;
        held.from = grip.at;
        held.last = grip.at;
        held.start = *now;
        held.beside = beside(run.worlds(), id, *now);
        held.turn = turn.value_or(run_layer::AxisAngle{});
        held.arrow_time = arrow_time(run, *now, view);
        held.place =
            tool == Tool::Throw ? scene::straight_on(*now, held.arrow_time) : now->position;
        held.amount =
            tool == Tool::Throw ? scene::throw_at(run.worlds(), id, *now, now->velocity).speed : Real{0};
        held_ = std::move(held);
        return std::nullopt;
    }
    if (!held_)
    {
        return std::nullopt;
    }
    if (grip.act == Grip::Act::Cancel)
    {
        held_.reset();
        return std::nullopt;
    }
    if (run.version() != held_->version || run.tick() != held_->tick)
    {
        // A number that was still being typed has been handed in, or a key of the same moment
        // has moved the clock: begin from there.
        if (grip.act == Grip::Act::LetGo)
        {
            held_.reset();
            return std::nullopt;
        }
        const Grip again{Grip::Act::Take, held_->part, grip.at, grip.in_steps};
        const view3d::PickView view_then = held_->view;
        take(again, held_->tool, run, id, view_then);
        return std::nullopt;
    }
    if (!same(grip.at, held_->last) || grip.act == Grip::Act::Hold)
    {
        move(grip, run, id);
    }
    if (grip.act == Grip::Act::LetGo)
    {
        std::optional<scene::Change> change = std::move(held_->change);
        held_.reset();
        return change;
    }
    return std::nullopt;
}

void Hands::move(const Grip& grip, const Playback& run, scene::Id id)
{
    Held& held = *held_;
    std::optional<scene::Change> change;
    Real amount = held.amount;
    Vec3 place = held.place;
    if (held.tool == Tool::Turn)
    {
        const std::optional<Real> by =
            view3d::turned(held.view, held.part, held.start.position, held.last, grip.at);
        held.last = grip.at;
        if (!by)
        {
            return;
        }
        held.turned += *by;
        amount = view3d::in_steps(held.turned, grip.in_steps ? turn_step : finest_turn);
        if (amount != Real{0})
        {
            const run_layer::AxisAngle to =
                run_layer::turned_further(held.turn, view3d::handle_axis(held.part), amount);
            change = scene::Set{id, "turn", {to.axis.x, to.axis.y, to.axis.z, to.angle}};
        }
    }
    else
    {
        held.last = grip.at;
        const bool throwing = held.tool == Tool::Throw;
        const Vec3 began = throwing ? scene::straight_on(held.start, held.arrow_time)
                                    : held.start.position;
        const auto* const road = road_of(run.worlds());
        const std::optional<Vec3> by =
            same(grip.at, held.from)
                ? std::optional{Vec3{}}
                : view3d::moved(held.view, road != nullptr ? Handle::X : held.part,
                                began + held.beside, held.from, grip.at);
        if (!by)
        {
            return;
        }
        const Real step =
            view3d::handy_step(held.view, began + held.beside) * (grip.in_steps ? 1.0 : finer);
        place = began + *by;
        if (same(grip.at, held.from))
        {
            place = began;
        }
        else if (road != nullptr)
        {
            // One number says it: how far along the road it is, or how fast it goes.
            scene::Change wanted =
                throwing ? scene::throw_at(run.worlds(), id, held.start,
                                           scene::velocity_to(held.start, place, held.arrow_time))
                               .change
                         : scene::Change{scene::put_at(run.worlds(), id, place)};
            scene::Change before =
                throwing ? scene::throw_at(run.worlds(), id, held.start, held.start.velocity).change
                         : scene::Change{scene::put_at(run.worlds(), id, began)};
            const Real one = throwing ? step / held.arrow_time : step;
            Real& value = value_of(wanted);
            value = rounded(by->x, step, value, one, value_of(before));
            const Real from = road->road().position(held.start.position.x);
            place = throwing ? held.start.position +
                                   view3d::road_place(road->road(), from).along *
                                       (value * held.arrow_time)
                             : view3d::road_place(road->road(), value).at;
            amount = throwing ? std::abs(value) : value;
            change = std::move(wanted);
        }
        else if (throwing)
        {
            // Its speed is what has to be round, and not the place of the tip.
            Vec3 velocity = scene::velocity_to(held.start, place, held.arrow_time);
            for (Real Vec3::*const part : {&Vec3::x, &Vec3::y, &Vec3::z})
            {
                velocity.*part = rounded((*by).*part, step, velocity.*part, step / held.arrow_time,
                                         held.start.velocity.*part);
            }
            const scene::Throw thrown = scene::throw_at(run.worlds(), id, held.start, velocity);
            place = scene::straight_on({held.start.position, velocity, held.start.mass},
                                       held.arrow_time);
            amount = thrown.speed;
            change = thrown.change;
        }
        else
        {
            for (Real Vec3::*const part : {&Vec3::x, &Vec3::y, &Vec3::z})
            {
                place.*part = rounded((*by).*part, step, place.*part, step, began.*part);
            }
            change = scene::put_at(run.worlds(), id, place);
        }
        // Where it could not be seen it cannot be aimed at: toward the horizon a few pixels
        // are a very long way.
        const Real depth =
            view3d::project(held.view.camera, held.view.aspect, place + held.beside).z;
        if (!(depth >= held.view.camera.near_plane) || !(depth <= held.view.camera.far_plane))
        {
            return;
        }
    }

    // Tried in a copy first. One that is refused leaves the thing where it was last all right.
    if (change == held.change && held.refusal.empty())
    {
        return;
    }
    scene::Worlds worlds = run.worlds();
    if (change)
    {
        const std::vector<scene::Problem> problems = worlds.apply(*change);
        if (!problems.empty())
        {
            held.refusal = sentence(problems.front().reason);
            return;
        }
    }
    held.refusal.clear();
    held.change = std::move(change);
    held.worlds = std::move(worlds);
    held.place = place;
    held.amount = amount;
}

ToolMarks Hands::marks(Tool tool, const Playback& run, scene::Id id,
                       const view3d::PickView& view) const
{
    ToolMarks marks;
    marks.view = view;
    const std::optional<scene::Motion> now = scene::motion_of(shown(run), id);
    if (!now || tool == Tool::Select || (tool == Tool::Turn && !turn_of(run.worlds(), id)))
    {
        return marks;
    }
    const Vec3 aside = held_ ? held_->beside : beside(run.worlds(), id, *now);
    const Vec3 at = now->position + aside;
    const bool on_a_road = road_of(run.worlds()) != nullptr;
    if (tool == Tool::Move)
    {
        marks.handles = view3d::move_handles(view, at);
        if (on_a_road) // the only way it can go
        {
            std::erase_if(marks.handles, [](const view3d::HandleShape& shape) {
                return shape.part != Handle::X;
            });
        }
    }
    else if (tool == Tool::Turn)
    {
        marks.handles = view3d::turn_handles(view, at);
    }
    else
    {
        const Vec3 tip = held_ ? held_->place
                               : scene::straight_on(*now, arrow_time(run, *now, view));
        marks.handles = view3d::throw_handles(view, at, tip + aside);
        if (ahead_ && basis_.id == id && (held_ || !run.moving()))
        {
            std::vector<Vec3> path = ahead_->path();
            for (Vec3& place : path)
            {
                place += aside;
            }
            marks.path = view3d::on_screen(view, path);
        }
    }
    if (!held_)
    {
        return marks;
    }
    marks.held = held_->part;
    if (!held_->refusal.empty())
    {
        marks.words = held_->refusal;
        marks.refused = true;
        return marks;
    }
    const auto length = [&run](Real value) {
        return run_layer::format_number(value) + ' ' + run.unit(run_layer::dimension::length);
    };
    switch (held_->tool)
    {
    case Tool::Move:
        marks.words =
            on_a_road ? length(held_->amount) + " along the road"
            : held_->part == Handle::Free
                ? run_layer::format_number(held_->place.x) + ", " +
                      run_layer::format_number(held_->place.y) + ", " + length(held_->place.z)
                : std::string{held_->part == Handle::X   ? "x = "
                              : held_->part == Handle::Y ? "y = "
                                                         : "z = "} +
                      length(view3d::along(held_->part, held_->place));
        break;
    case Tool::Turn:
        marks.words = run_layer::format_number(run_layer::degrees_of(held_->amount)) + " degrees";
        break;
    case Tool::Throw:
        marks.words = run_layer::format_number(held_->amount) + ' ' +
                      run.unit(run_layer::dimension::velocity);
        break;
    case Tool::Select:
        break;
    }
    return marks;
}

void Hands::look_ahead(Tool tool, const Playback& run, scene::Id id, std::optional<double> budget)
{
    if (tool != Tool::Throw || (!held_ && run.moving()) || !scene::motion_of(run.worlds(), id))
    {
        ahead_.reset();
        return;
    }
    Basis basis{run.version(), run.tick(), id, run.speed_exponent(),
                held_ ? held_->change : std::nullopt};
    if (!ahead_ || basis != basis_)
    {
        auto steps = static_cast<std::uint64_t>(
            std::clamp(watching * std::ldexp(1.0, run.speed_exponent()) / run.dt(), 1.0,
                       static_cast<double>(most_steps)));
        const scene::Timeline& now = run.scene();
        if (!basis.change && now.done() < now.changes().size())
        {
            // After going back the later changes are still to come, and the path ends there.
            steps = std::min(steps, now.changes()[now.done()].tick - run.tick());
        }
        ahead_.emplace(run.worlds(), basis.change, id, steps);
        basis_ = std::move(basis);
    }
    const auto start = std::chrono::steady_clock::now();
    while (ahead_->step())
    {
        if (budget && std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
                              .count() > *budget)
        {
            break;
        }
    }
}
} // namespace viewer
