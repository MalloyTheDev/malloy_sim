#include <malloy/view3d/water.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include <malloy/pipes/measures.hpp>
#include <malloy/view3d/road.hpp>

namespace malloy::view3d
{
namespace
{
using pipes::kOutside;
using pipes::VesselKind;
using math::Vec2;

constexpr Real pi = 3.14159265358979323846;
constexpr Real thinnest = 0.006; // of a pipe, as a part of the radius of the view
constexpr std::size_t jet_pieces = 10;
constexpr Real most_marks = 200;  // in one pipe
constexpr Real far_up = 50.0;     // m: from here on the floor comes up to the lowest thing

Vec3 level(const Vec3& v) { return {v.x, v.y, 0.0}; }

Vec3 turned(const Vec3& v, Real angle) // about z
{
    const Real c = std::cos(angle);
    const Real s = std::sin(angle);
    return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}

// A vessel as it is drawn.
struct Shown
{
    Vec3 at{};        // the middle of the floor or the bed, or of a junction or a main
    Real radius{0.0};
    Real top{0.0};    // the rim, or the surface of a lake
    bool mains{false};
    Vec3 along{0.0, 1.0, 0.0}; // of a main
    Real widest{0.0}; // of the pipes at it, half of that
    std::vector<Real> taken{}; // the directions on the ground that pipes go in, as angles
};

// A pipe as it is drawn.
struct Way
{
    Vec3 from{};
    Vec3 to{};
    Real radius{0.0};
    std::size_t source{0};
    Vec3 jet{}; // the way that water leaves an end in the air
};

class Drawer
{
public:
    Drawer(const pipes::PipeWorld& world, const std::vector<Vec2>& places, const Bounds& view)
        : world_{world}, places_{places}, view_{view}, thin_{thinnest * view.radius}
    {
        frame_.tick = world.tick_count();
        frame_.time = world.elapsed_time();
    }

    Frame draw()
    {
        for (const pipes::Pipe& pipe : world_.pipes())
        {
            widths_.push_back(std::max(pipe.diameter * Real{0.5}, thin_));
        }
        lay_out_vessels();
        for (std::size_t i = 0; i < world_.pipes().size(); ++i)
        {
            ways_.push_back(lay_pipe(i));
        }
        find_floor();
        for (std::size_t i = 0; i < shown_.size(); ++i)
        {
            draw_vessel(i);
        }
        for (const Way& way : ways_)
        {
            draw_pipe(way);
        }
        draw_floor();
        return std::move(frame_);
    }

private:
    void put(const Vec3& a, const Vec3& b, Real radius, Real end_radius, std::size_t source,
             Role role)
    {
        if (!math::is_finite(a) || !math::is_finite(b) || !math::is_finite(radius) ||
            !math::is_finite(end_radius))
        {
            ++frame_.dropped;
            return;
        }
        frame_.tubes.push_back({a, b, radius, end_radius, source, role});
    }

    void lay_out_vessels()
    {
        const std::vector<pipes::Vessel>& vessels = world_.vessels();
        for (std::size_t i = 0; i < vessels.size(); ++i)
        {
            Shown one;
            const Vec2 place = i < places_.size() ? places_[i] : Vec2{};
            one.at = {place.x, place.y, vessels[i].elevation};
            one.widest = thin_;
            shown_.push_back(one);
        }
        std::vector<Real> deepest(vessels.size(), 0.0);
        for (std::size_t i = 0; i < world_.pipes().size(); ++i)
        {
            const pipes::Pipe& pipe = world_.pipes()[i];
            for (const pipes::End* const end : {&pipe.from, &pipe.to})
            {
                if (end->vessel == kOutside)
                {
                    continue;
                }
                Shown& here = shown_[end->vessel];
                here.widest = std::max(here.widest, widths_[i]);
                deepest[end->vessel] = std::max(deepest[end->vessel],
                                                vessels[end->vessel].elevation - end->height);
                const pipes::End& other = end == &pipe.from ? pipe.to : pipe.from;
                if (other.vessel != kOutside)
                {
                    const Vec3 to = shown_[other.vessel].at - here.at;
                    here.taken.push_back(std::atan2(to.y, to.x));
                }
            }
        }
        for (std::size_t i = 0; i < vessels.size(); ++i)
        {
            Shown& one = shown_[i];
            switch (vessels[i].kind)
            {
            case VesselKind::Tank:
                one.radius = std::sqrt(vessels[i].area / pi);
                one.top = vessels[i].elevation + vessels[i].height;
                break;
            case VesselKind::Junction:
                one.radius = std::max(Real{1.7} * one.widest, Real{0.03});
                break;
            case VesselKind::Lake:
                lay_out_lake(i, deepest[i]);
                break;
            }
        }
    }

    void lay_out_lake(std::size_t i, Real deepest)
    {
        Shown& one = shown_[i];
        const Real surface = world_.vessels()[i].elevation;
        one.top = surface;
        one.mains = pipes::is_main(world_.vessels(), world_.pipes(), i);
        if (one.mains)
        {
            one.radius = std::max(Real{2.5} * one.widest, Real{0.2});
            one.at.z = surface - pipes::mouth_depth(world_.vessels(), world_.pipes(), i);
            // Across the first pipe that goes out of it.
            one.along = turned({0.0, 1.0, 0.0}, one.taken.empty() ? Real{0} : one.taken.front());
            return;
        }
        // So large that it can be seen, and that nothing else stands in it.
        Real nearest = 12.0;
        for (std::size_t k = 0; k < shown_.size(); ++k)
        {
            const Real apart = math::length(level(shown_[k].at - one.at));
            nearest = k == i || !(apart > Real{0}) ? nearest : std::min(nearest, apart);
        }
        one.radius = Real{0.3} * nearest;
        one.at.z = surface - std::max(deepest + Real{2} * one.widest, Real{0.2} * one.radius);
    }

    // Where a pipe goes into a vessel, as seen from `other`.
    Vec3 mouth(const pipes::End& end, const Vec3& other, Real radius) const
    {
        const Shown& here = shown_[end.vessel];
        const Vec3 away = level(other - here.at);
        const Vec3 out = math::normalize(away);
        switch (world_.vessels()[end.vessel].kind)
        {
        case VesselKind::Tank:
        {
            const Real height = here.at.z + std::max(end.height, std::min(radius, here.radius));
            const Vec3 middle{here.at.x, here.at.y, height};
            return math::length(away) > here.radius ? middle + out * here.radius : middle;
        }
        case VesselKind::Lake:
            if (!here.mains)
            {
                return Vec3{here.at.x, here.at.y, end.height} + out * (here.radius * Real{0.5});
            }
            break;
        case VesselKind::Junction:
            break;
        }
        return here.at;
    }

    // Into the middle of the widest gap between the pipes that are there.
    Vec3 outward(Shown& here) const
    {
        Real way = 0.0;
        if (!here.taken.empty())
        {
            std::sort(here.taken.begin(), here.taken.end());
            Real widest = here.taken.front() + Real{2} * pi - here.taken.back();
            way = here.taken.back() + widest * Real{0.5};
            for (std::size_t i = 1; i < here.taken.size(); ++i)
            {
                // By more than rounding, so that equal ones go to the same one everywhere.
                const Real gap = here.taken[i] - here.taken[i - 1];
                if (gap > widest + Real{1e-9})
                {
                    widest = gap;
                    way = here.taken[i - 1] + gap * Real{0.5};
                }
            }
        }
        const Vec3 out = turned({1.0, 0.0, 0.0}, way);
        here.taken.push_back(std::atan2(out.y, out.x));
        return out;
    }

    Way lay_pipe(std::size_t i)
    {
        const pipes::Pipe& pipe = world_.pipes()[i];
        const Real radius = widths_[i];
        const bool leaves = pipe.to.vessel == kOutside;
        if (!leaves && pipe.from.vessel != kOutside)
        {
            const Vec3 from = shown_[pipe.from.vessel].at;
            return {mouth(pipe.from, shown_[pipe.to.vessel].at, radius),
                    mouth(pipe.to, from, radius), radius, i, {}};
        }
        const pipes::End& inner = leaves ? pipe.from : pipe.to;
        const pipes::End& outer = leaves ? pipe.to : pipe.from;
        if (inner.vessel == kOutside)
        {
            return {{}, {}, 0.0, i, {}};
        }
        Shown& here = shown_[inner.vessel];
        const Vec3 out = outward(here);
        const Vec3 start = mouth(inner, here.at + out * (Real{2} * here.radius + Real{1}), radius);
        const Real rise = outer.height - start.z;
        // A tap or a hole has almost no length, and its mouth is where the scene says all the same.
        const bool reaches = pipe.length >= std::abs(rise);
        const Real run = std::sqrt(std::max(pipe.length * pipe.length - rise * rise, Real{0}));
        const Real least = std::max(Real{4} * radius, Real{0.3} * std::abs(rise));
        const Vec3 end = level(start) + out * (reaches && run + std::abs(rise) > Real{4} * radius
                                                   ? run
                                                   : std::max(run, least)) +
                         Vec3{0.0, 0.0, outer.height};
        outlets_.push_back(end.z - radius);
        // Straight on where the pipe goes down, and level from the others.
        const Vec3 along = math::normalize(end - start);
        const Vec3 jet = reaches && along.z < Real{-0.7} ? along : out;
        return leaves ? Way{start, end, radius, i, jet} : Way{end, start, radius, i, jet};
    }

    void find_floor()
    {
        Real lowest = std::numeric_limits<Real>::infinity();
        Real tallest = 0.0;
        for (std::size_t i = 0; i < shown_.size(); ++i)
        {
            const Shown& one = shown_[i];
            const bool round = one.mains || world_.vessels()[i].kind == VesselKind::Junction;
            const Real bottom = round ? one.at.z - one.radius : one.at.z;
            lowest = std::min(lowest, bottom);
            tallest = std::max(tallest, round ? Real{0} : one.top - one.at.z);
        }
        // What runs out needs some way to fall, or there is nothing to see of it.
        const Real fall = tallest > Real{0} ? Real{0.3} * tallest : Real{0.5};
        for (const Real outlet : outlets_)
        {
            lowest = std::min(lowest, outlet - fall);
        }
        floor_ = lowest > far_up && math::is_finite(lowest) ? lowest : std::min(lowest, Real{0});
    }

    void draw_vessel(std::size_t i)
    {
        const pipes::Vessel& vessel = world_.vessels()[i];
        const Shown& one = shown_[i];
        if (vessel.kind == VesselKind::Junction)
        {
            if (!math::is_finite(one.at) || !math::is_finite(one.radius))
            {
                ++frame_.dropped;
                return;
            }
            frame_.spheres.push_back({one.at, one.radius, i, Role::Junction, {}});
            return;
        }
        if (one.mains)
        {
            const Vec3 half = one.along * (Real{5} * one.radius);
            put(one.at - half, one.at + half, one.radius, one.radius, i, Role::Mains);
            return;
        }
        const Vec3 up{0.0, 0.0, 1.0};
        const Vec3 rim{one.at.x, one.at.y, one.top};
        if (vessel.kind == VesselKind::Lake)
        {
            put(one.at, rim, one.radius, one.radius, i, Role::Lake);
        }
        else
        {
            put(one.at, rim, one.radius, one.radius, i, Role::Tank);
            // What stands above the rim runs over in the next step. The last of it can be less
            // than what a height has digits for.
            const Vec3 surface = one.at + up * std::min(vessel.level, vessel.height);
            if (surface.z > one.at.z)
            {
                const Real wet = one.radius * Real{0.985};
                put(one.at, surface, wet, wet, i, Role::Water);
            }
        }
        const Real lifted = one.at.z - floor_;
        if (lifted > Real{0.002} * view_.radius)
        {
            const Real leg = std::min(std::max(Real{0.05} * one.radius, thin_ * Real{0.7}),
                                      Real{0.3} * one.radius);
            for (const Real turn : {Real{0.25}, Real{0.75}, Real{1.25}, Real{1.75}})
            {
                const Vec3 foot = Vec3{one.at.x, one.at.y, floor_} +
                                  turned(Vec3{one.radius - leg, 0.0, 0.0}, turn * pi);
                put(foot, foot + up * lifted, leg, leg, i, Role::Stand);
            }
        }
    }

    void draw_pipe(const Way& way)
    {
        const pipes::Pipe& pipe = world_.pipes()[way.source];
        const Real r = way.radius;
        const Vec3 whole = way.to - way.from;
        const Real length = math::length(whole);
        if (!(length > Real{0}))
        {
            ++frame_.dropped;
            return;
        }
        const Vec3 along = whole / length;
        put(way.from, way.to, r, r, way.source, Role::Pipe);

        // A side of it that is as high as can be, and one that is level.
        Vec3 sideways = math::normalize(math::cross(along, Vec3{0.0, 0.0, 1.0}));
        if (!(math::length_squared(sideways) > Real{0}))
        {
            sideways = {0.0, 1.0, 0.0};
        }
        const Vec3 over = math::cross(sideways, along);
        if (pipe.has_pump())
        {
            // Near where the water comes from, as real ones are, and as large as can be seen.
            const Real size = std::max(Real{3.4} * r, Real{0.03} * view_.radius);
            const Vec3 middle = way.from + along * std::min(Real{0.3} * length, Real{5} * size);
            const Vec3 side = middle + sideways * (Real{0.5} * size);
            put(middle - sideways * (Real{0.5} * size), side, size, size, way.source, Role::Pump);
            put(side, side + sideways * (Real{1.6} * size), Real{0.62} * size, Real{0.62} * size,
                way.source, Role::Motor);
        }
        if (pipe.opening < Real{1})
        {
            const Vec3 at = way.from + whole * (pipe.has_pump() ? Real{0.8} : Real{0.5});
            put(at, at + over * (Real{3} * r), Real{0.5} * r, Real{0.5} * r, way.source,
                Role::Valve);
            put(at + over * (Real{3} * r), at + over * (Real{3.6} * r), Real{2.4} * r,
                Real{2.4} * r, way.source, Role::Valve);
        }
        draw_flow(way, along, length);
        if (pipe.to.vessel == kOutside && pipe.flow > Real{0})
        {
            const Real narrow = pipe.jet_diameter > Real{0} ? pipe.jet_diameter / pipe.diameter
                                                            : Real{1};
            draw_jet(way.to, way.jet, pipes::jet_speed(pipe, pipe.flow), r * narrow, way.source);
        }
        if (pipe.from.vessel == kOutside && pipe.flow < Real{0})
        {
            draw_jet(way.from, way.jet, std::abs(pipes::flow_speed(pipe, pipe.flow)), r,
                     way.source);
        }
    }

    // Arrowheads that have come as far as the water has since the pipe was joined on.
    void draw_flow(const Way& way, const Vec3& along, Real length)
    {
        const pipes::Pipe& pipe = world_.pipes()[way.source];
        constexpr Real slowest = 1e-4; // m/s: nobody would see it move
        if (!(std::abs(pipes::flow_speed(pipe, pipe.flow)) > slowest))
        {
            return;
        }
        const Real head = Real{4} * way.radius;
        // A thin one would not be seen for what it is.
        const Real wide = (way.radius > Real{2} * thin_ ? Real{1.35} : Real{1.7}) * way.radius;
        const Real apart =
            std::max({Real{3} * head, Real{0.12} * view_.radius, length / most_marks});
        const Real gone = world_.pipe_tallies()[way.source].volume / pipe.bore();
        Real at = std::fmod(gone, apart);
        at = at < Real{0} ? at + apart : at;
        for (; at + head < length; at += apart)
        {
            const Vec3 tail = way.from + along * at;
            const Vec3 tip = tail + along * head;
            const bool back = pipe.flow < Real{0};
            put(back ? tip : tail, back ? tail : tip, wide, 0.0, way.source,
                Role::Flow);
        }
    }

    void draw_jet(const Vec3& at, const Vec3& along, Real speed, Real radius, std::size_t source)
    {
        const Vec3 start = along * speed;
        const Real g = world_.pipe_settings().gravity;
        const Real high = std::max(at.z - floor_, Real{0});
        // A very fast one goes out of sight, and is not followed any farther.
        const Real time = std::min((start.z + std::sqrt(start.z * start.z + Real{2} * g * high)) / g,
                                   Real{4} * view_.radius / std::max(speed, Real{1e-9}));
        Vec3 before = at;
        for (std::size_t i = 1; i <= jet_pieces; ++i)
        {
            const Real t = time * static_cast<Real>(i) / static_cast<Real>(jet_pieces);
            const Vec3 next = at + start * t - Vec3{0.0, 0.0, Real{0.5} * g * t * t};
            put(before, next, radius, radius, source, Role::Jet);
            before = next;
        }
    }

    void draw_floor()
    {
        Patch patch;
        patch.source = no_source;
        patch.offset = floor_;
        patch.center = {view_.center.x, view_.center.y, floor_};
        patch.half_size = Real{2} * view_.radius;
        const Vec3 u = patch.u * patch.half_size;
        const Vec3 v = patch.v * patch.half_size;
        patch.corners = {patch.center - u - v, patch.center + u - v, patch.center + u + v,
                         patch.center - u + v};
        if (!math::is_finite(patch.center) || !math::is_finite(patch.half_size))
        {
            ++frame_.dropped;
            return;
        }
        frame_.patches.push_back(patch);
    }

    const pipes::PipeWorld& world_;
    const std::vector<Vec2>& places_;
    Bounds view_;
    Real thin_;
    Real floor_{0.0};
    std::vector<Real> widths_;   // half of what each pipe is drawn with
    std::vector<Real> outlets_;  // heights
    std::vector<Shown> shown_;
    std::vector<Way> ways_;
    Frame frame_;
};
} // namespace

Vec3 to_shown(const pipes::PipeWorld& world, std::size_t vessel)
{
    const pipes::Vessel& one = world.vessels()[vessel];
    return {0.0, 0.0,
            one.kind == VesselKind::Tank ? one.height * Real{0.5}
            : pipes::is_main(world.vessels(), world.pipes(), vessel)
                ? -pipes::mouth_depth(world.vessels(), world.pipes(), vessel)
                : Real{0}};
}

Frame build_frame(const pipes::PipeWorld& world, const std::vector<Vec2>& places,
                  const Bounds& view)
{
    return Drawer{world, places, view}.draw();
}
} // namespace malloy::view3d
