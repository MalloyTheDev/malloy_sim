#include "helpers.hpp"
#include "shuttle.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// Random hands, random lists of modifiers and damaged meshes. What must always hold: a mesh
// keeps its rules, a refused step changes nothing, the same steps give the same mesh, and a
// mass that is called known is one that two other ways agree with.
namespace
{
using namespace model_tests;

class Random
{
public:
    explicit Random(std::uint64_t seed) : source_{seed} {}

    Real real(Real from, Real to)
    {
        return from + (to - from) * (static_cast<Real>(source_() >> 11U) * 0x1p-53);
    }
    int whole(int from, int to)
    {
        return from + static_cast<int>(source_() % static_cast<std::uint64_t>(to - from + 1));
    }
    bool one_in(int count) { return whole(1, count) == 1; }
    // A place in a list of this size, 0 for an empty one.
    Id place(std::size_t size)
    {
        return static_cast<Id>(source_() % std::max<std::size_t>(size, 1));
    }

private:
    std::mt19937_64 source_;
};

struct Counts
{
    int done{0};
    int refused{0};
    int modified{0};
    int not_modified{0};
    int known{0};
    int unknown{0};
};

// One model, from one seed.
class Trial
{
public:
    Trial(std::uint64_t seed, Counts& counts)
        : random_{seed}, counts_{counts}, gentle_{!random_.one_in(3)}
    {
    }

    void use_hands();
    void damage(const Loose& good);
    bool ok() const { return problem_.empty(); }
    const std::string& problem() const { return problem_; }

private:
    void stop(const std::string& why) { problem_ = problem_.empty() ? why : problem_; }
    void check(const Mesh& mesh, const std::string& after);
    std::vector<Id> some(std::size_t size, const std::function<bool(Id)>& alive, int most);
    Step any_step(const Mesh& mesh);
    Modifier any_modifier();
    void weigh_it(const Mesh& mesh);

    Random random_;
    Counts& counts_;
    bool gentle_; // small moves, which leave more models whole
    std::string problem_;
};

void Trial::check(const Mesh& mesh, const std::string& after)
{
    const std::string broken = mesh.broken_rule();
    if (!broken.empty())
    {
        stop(after + ": " + broken);
    }
}

std::vector<Id> Trial::some(std::size_t size, const std::function<bool(Id)>& alive, int most)
{
    const bool in_a_row = random_.one_in(2);
    const int wanted = random_.whole(1, most);
    std::vector<Id> out;
    Id at = random_.place(size);
    for (int i = 0; i < 4 * wanted && static_cast<int>(out.size()) < wanted; ++i)
    {
        if (alive(at) && std::find(out.begin(), out.end(), at) == out.end())
        {
            out.push_back(at);
        }
        at = in_a_row ? static_cast<Id>((at + 1) % std::max<std::size_t>(size, 1))
                      : random_.place(size);
    }
    return out;
}

Step Trial::any_step(const Mesh& mesh)
{
    const auto faces = [&](int most) {
        return some(mesh.faces().size(), [&](Id f) { return mesh.face_alive(f); }, most);
    };
    const auto edges = [&](int most) {
        return some(mesh.marks().size(), [&](Id e) { return mesh.edge_alive(e); }, most);
    };
    const auto points = [&](int most) {
        return some(mesh.points().size(), [&](Id p) { return mesh.point_alive(p); }, most);
    };
    const auto whole = [&](int from, int to) {
        return static_cast<Real>(random_.whole(from, to));
    };
    const auto real = [&](Real from, Real to) { return random_.real(from, to); };
    const auto sign = [&] { return random_.one_in(2) ? 1.0 : -1.0; };
    const Real size = gentle_ ? 0.15 : random_.one_in(10) ? 10.0 : 1.0;
    Step s;
    // A new shape now and then, and otherwise something done to what is there.
    s.tool = static_cast<Tool>(random_.one_in(16)
                                   ? random_.whole(0, 2)
                                   : random_.whole(3, static_cast<int>(tool_count) - 1));
    switch (s.tool)
    {
    case Tool::Box:
        s.numbers = {real(0.1, 2), real(0.1, 2), real(0.1, 2),
                     real(-2, 2),  real(-2, 2),  real(-2, 2)};
        break;
    case Tool::Cylinder:
        s.numbers = {real(0.1, 1), real(0.1, 2), whole(2, 12),
                     real(-2, 2),  real(-2, 2),  real(-2, 2)};
        break;
    case Tool::Ball:
        s.numbers = {real(0.1, 1), whole(1, 6), whole(3, 8),
                     real(-2, 2),  real(-2, 2), real(-2, 2)};
        break;
    case Tool::Move:
        s.points = points(4);
        s.numbers = {real(-size, size), real(-size, size), real(-size, size)};
        break;
    case Tool::Turn:
        s.faces = faces(3);
        s.numbers = {0, 0, 0, real(-1, 1), real(-1, 1), real(-1, 1), real(-180, 180)};
        break;
    case Tool::Size:
        s.edges = edges(3);
        s.numbers = {0, 0, 0, real(-0.1, 2), real(0.1, 2), real(0.1, 2)};
        break;
    case Tool::Pull:
        s.faces = faces(5);
        s.numbers = {real(-size, size), 0, 0, 0, whole(0, 3)};
        if (random_.one_in(3))
        {
            s.numbers[static_cast<std::size_t>(random_.whole(1, 3))] = sign();
        }
        break;
    case Tool::Inset:
        s.faces = faces(4);
        s.numbers = {real(0.0, 0.3), whole(0, 3)};
        break;
    case Tool::RingCut:
    {
        s.edges = edges(1);
        const int cuts = random_.whole(1, 3);
        s.numbers = {static_cast<Real>(cuts)};
        for (int i = 0; i < cuts; ++i)
        {
            s.numbers.push_back((i + real(0.1, 0.9)) / cuts);
        }
        break;
    }
    case Tool::PlaneCut:
        s.numbers = {real(-0.5, 0.5), real(-0.5, 0.5), real(-0.5, 0.5), real(-1, 1),
                     real(-1, 1),     real(-1, 1),     whole(0, 2)};
        if (random_.one_in(2))
        {
            s.numbers = {0, 0, 0, 0, sign(), 0, whole(0, 2)};
        }
        break;
    case Tool::Round:
        s.edges = edges(6);
        s.numbers = {real(0.001, 0.2), whole(1, 4)};
        break;
    case Tool::Join:
        s.points = points(3);
        s.numbers = {real(-1, 1), real(-1, 1), real(-1, 1), whole(0, 1)};
        break;
    case Tool::Bridge: s.faces = faces(2); break;
    case Tool::Delete: s.faces = faces(3); break;
    case Tool::Fill:
        s.edges = some(
            mesh.marks().size(),
            [&](Id e) {
                return mesh.edge_alive(e) && (mesh.halves()[2 * e].face == none ||
                                              mesh.halves()[2 * e + 1].face == none);
            },
            1);
        break;
    case Tool::Paint:
        s.faces = faces(4);
        s.numbers = {whole(0, 4)};
        break;
    case Tool::SetMark:
        s.edges = edges(4);
        s.numbers = {whole(0, 2), whole(0, 1)};
        break;
    case Tool::Between:
        s.faces = faces(2);
        s.numbers = {real(0, 2)};
        break;
    }
    if (random_.one_in(200) && !s.numbers.empty())
    {
        s.numbers[0] = std::numeric_limits<Real>::quiet_NaN();
    }
    if (random_.one_in(200))
    {
        s.faces.push_back(static_cast<Id>(mesh.faces().size() + 3));
    }
    return s;
}

Modifier Trial::any_modifier()
{
    Modifier m;
    m.rule = static_cast<Rule>(random_.whole(0, static_cast<int>(rule_count) - 1));
    const auto whole = [&](int from, int to) {
        return static_cast<Real>(random_.whole(from, to));
    };
    switch (m.rule)
    {
    case Rule::Mirror: m.numbers = {whole(1, 3), random_.one_in(2) ? 1.0 : -1.0}; break;
    case Rule::Round:
        m.numbers = {random_.real(0.001, 0.1), whole(1, 4), random_.real(5, 90)};
        break;
    case Rule::Repeat:
        m.numbers = {whole(1, 4), random_.real(-1, 1), random_.real(-1, 1),
                     random_.real(-1, 1)};
        break;
    case Rule::Smooth: m.numbers = {whole(1, 2)}; break;
    case Rule::Hollow: m.numbers = {random_.real(0.001, 0.1)}; break;
    }
    return m;
}

void Trial::weigh_it(const Mesh& mesh)
{
    const Weight w = weight_of(mesh);
    if (w.known != (w.total.mass > 0.0) || w.known != w.reason.empty())
    {
        stop("a mass that is neither known nor unknown");
    }
    ++(w.known ? counts_.known : counts_.unknown);
    if (!w.known)
    {
        return;
    }
    // The volume of the same triangles, counted another way.
    const Triangles all = triangulate(mesh);
    const Real volume = volume_of(all);
    const Box space = bounds(mesh);
    if (std::abs(volume - w.volume) >
        1e-9 * std::abs(volume) + 1e-12 * std::pow(space.size(), 3))
    {
        stop("two ways to the volume differ: " + std::to_string(volume) + " and " +
             std::to_string(w.volume));
    }
    // And points thrown at it: each one has to be inside once or outside, and the share of
    // those inside has to fit the volume.
    const int count = std::clamp(static_cast<int>(200'000 / all.triangles.size()), 20, 1000);
    int inside = 0;
    for (int i = 0; i < count; ++i)
    {
        const Vec3 at{random_.real(space.low.x, space.high.x),
                      random_.real(space.low.y, space.high.y),
                      random_.real(space.low.z, space.high.z)};
        const Real times = solid_angle(all, at);
        if (std::abs(times) > 1e-6 && std::abs(times - 1.0) > 1e-6)
        {
            stop("the mass is called known, but a point is inside " + std::to_string(times) +
                 " times");
        }
        inside += times > 0.5 ? 1 : 0;
    }
    const Vec3 size = space.high - space.low;
    const Real share = w.volume / (size.x * size.y * size.z);
    // Six standard deviations of a share of `count` throws.
    const Real spread = std::sqrt(share * (1.0 - share) / count) + 1.0 / count;
    if (std::abs(static_cast<Real>(inside) / count - share) > 6.0 * spread)
    {
        stop("the share of points inside doesn't fit the volume");
    }
}

void Trial::use_hands()
{
    const int length = gentle_ ? random_.whole(3, 15) : 40;
    std::vector<Step> steps{{Tool::Box, {}, {}, {}, {1, 1, 1, 0, 0, 0}}};
    Mesh mesh = box();
    for (int i = 0; i < length && mesh.face_count() < 4000 && ok(); ++i)
    {
        const Step step = any_step(mesh);
        const Mesh before = mesh;
        const std::string refusal = apply(mesh, step);
        if (!refusal.empty())
        {
            ++counts_.refused;
            if (!same_bits(mesh, before))
            {
                stop(std::string{"a refused step changed something: "} + tool_name(step.tool) +
                     ", " + refusal);
            }
            continue;
        }
        ++counts_.done;
        steps.push_back(step);
        check(mesh, tool_name(step.tool));
    }
    const Replayed again = replay({}, steps);
    if (!again.ok() || !same_bits(again.mesh, mesh))
    {
        stop("the second time the steps give another mesh");
    }
    weigh_it(mesh);
    for (int i = random_.whole(1, 3); i > 0 && ok(); --i)
    {
        const Modifier modifier = any_modifier();
        Made made = apply(mesh, modifier);
        ++(made.ok() ? counts_.modified : counts_.not_modified);
        if (!made.ok() && !same_bits(made.mesh, mesh))
        {
            stop("a refused modifier changed something: " + made.problem);
        }
        mesh = std::move(made.mesh);
        check(mesh, "modifier " + std::to_string(static_cast<int>(modifier.rule)));
    }
    if (mesh.face_count() < 20000)
    {
        weigh_it(mesh);
    }
    // What came out is a mesh like any other, walls from Hollow included.
    for (int i = 0; i < 5 && ok(); ++i)
    {
        const Step step = any_step(mesh);
        apply(mesh, step);
        check(mesh, std::string{"after the modifiers, "} + tool_name(step.tool));
    }
    if (mesh.face_count() < 20000)
    {
        weigh_it(mesh);
    }
}

void Trial::damage(const Loose& good)
{
    Loose loose = good;
    for (int i = random_.whole(1, 8); i > 0; --i)
    {
        const std::size_t f = random_.place(loose.faces.size());
        const std::size_t p = random_.place(loose.points.size());
        std::vector<std::uint32_t>& face = loose.faces[f];
        switch (random_.whole(0, 9))
        {
        case 0:
            loose.faces.erase(loose.faces.begin() + static_cast<std::ptrdiff_t>(f));
            loose.material.erase(loose.material.begin() + static_cast<std::ptrdiff_t>(f));
            break;
        case 1: std::reverse(face.begin(), face.end()); break;
        case 2:
            loose.faces.push_back(std::vector<std::uint32_t>{face});
            loose.material.push_back(0);
            break;
        case 3:
            loose.points[p] =
                Vec3{random_.real(-9, 9), random_.real(-9, 9), random_.real(-9, 9)};
            break;
        case 4:
            loose.points[p].x =
                random_.one_in(2) ? std::numeric_limits<Real>::quiet_NaN() : 1e300;
            break;
        case 5: face.assign(4, random_.place(0xffffffff)); break;
        case 6:
            if (!face.empty())
            {
                face.pop_back();
            }
            break;
        case 7:
            loose.faces.push_back({static_cast<std::uint32_t>(p),
                                   random_.place(loose.points.size()),
                                   random_.place(loose.points.size())});
            loose.material.push_back(0);
            break;
        default: face.clear(); break;
        }
    }
    const Real reach = random_.one_in(3) ? 0.0 : std::pow(10.0, random_.real(-9, -1));
    Tidied out = tidy(loose, reach, !random_.one_in(4));
    if (!out.ok())
    {
        stop("tidy: " + out.problem);
    }
    check(out.mesh, "tidy");
    merge_flat(out.mesh, random_.real(0, 2));
    check(out.mesh, "merge");
    weigh_it(out.mesh);
}
} // namespace

int random_tests(int runs, std::uint64_t seed); // called by main() in model_tests.cpp

int random_tests(int runs, std::uint64_t seed)
{
    const Shuttle shuttle = make_shuttle();
    const Made whole = apply(half_shuttle(), shuttle.stack.front()); // mirrored
    const Loose good = to_loose(whole.mesh);
    Counts counts;
    for (int i = 0; i < runs; ++i)
    {
        Trial trial{seed + static_cast<std::uint64_t>(i), counts};
        trial.use_hands();
        trial.damage(good);
        if (!trial.ok())
        {
            std::cerr << "random model " << seed + static_cast<std::uint64_t>(i)
                      << " failed: " << trial.problem() << '\n';
            return 1;
        }
    }
    std::cout << runs << " random models: " << counts.done << " steps done and "
              << counts.refused << " refused, " << counts.modified << " modifiers done and "
              << counts.not_modified << " refused, mass known " << counts.known
              << " times and unknown " << counts.unknown << " times\n";
    return 0;
}
