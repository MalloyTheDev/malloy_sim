#include <malloy/model/detail/editing.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// Rounding edges, with own rules rather than a published method: every chosen edge becomes a
// strip that starts one width away on both of its faces, and in between follows the circle
// that touches both faces there. A corner where three strips meet gets a round patch, others
// get a flat or a fan. With one step the strip is flat.
namespace malloy::model::detail
{
namespace
{
constexpr const char* too_sharp =
    "Two edges meet at a very sharp point here, so the rounding has no room.";
constexpr const char* folds_over = "The rounding would fold over itself here.";

// Edges whose two faces lie on each other, back to back or front to front.
std::size_t flat_folds(const Mesh& mesh)
{
    std::size_t count = 0;
    for (Id e = 0; e < mesh.marks().size(); ++e)
    {
        const Id a = mesh.edge_alive(e) ? mesh.halves()[2 * e].face : none;
        const Id b = mesh.edge_alive(e) ? mesh.halves()[2 * e + 1].face : none;
        count += a != none && b != none && math::dot(mesh.normal(a), mesh.normal(b)) < -1 + 1e-9
                   ? 1U
                   : 0U;
    }
    return count;
}

constexpr const char* at_a_hole =
    "Edges that end at a hole or at a pinched point can't be rounded.";
constexpr const char* unclosed = "The corner can't be closed.";

// What closes the space between the strips that meet at a point.
struct Patch
{
    std::vector<Id> ring;
    bool triangle{false};          // three equal sides of `steps` edges each
    bool blunt{false};             // the end of one strip, a flat of any outline
    std::array<Vec3, 3> normals{}; // for a triangle: the faces at its corners
    std::array<Real, 3> radii{};   // and the radii of its sides
    std::uint8_t material{0};
};

// The edges around one point with a rounded edge, counter-clockwise, and what becomes of
// them. Corner i lies between edge i and edge i + 1, in the face of fan[i].
struct Meeting
{
    Id point{none};
    std::vector<Id> fan;                // half-edges out of the point
    std::vector<Vec3> along;            // their directions
    std::vector<std::uint8_t> rounded;  // whether each one is
    std::vector<std::size_t> rounds;    // those that are
    bool open{false};                   // on the open middle of a half model
    std::vector<Id> slid;               // for an edge that is not: where the point goes on it
    std::vector<std::vector<Id>> turns; // by corner: its new points, counter-clockwise
    std::vector<std::vector<Vec3>> sections; // by edge: the inner points of its strip's section
    std::vector<Real> radii;                 // by edge

    std::size_t size() const { return fan.size(); }
    std::size_t before(std::size_t i) const { return (i + size() - 1) % size(); }
    std::size_t after(std::size_t i) const { return (i + 1) % size(); }
    // Whether all corners from edge `from` to edge `to` are one and the same point.
    bool is_one_point(std::size_t from, std::size_t to) const
    {
        for (std::size_t c = from; c != to; c = after(c))
        {
            if (turns[c].size() != 1 || turns[c].front() != turns[from].front())
            {
                return false;
            }
        }
        return true;
    }
};

class Rounding
{
public:
    Rounding(const Mesh& mesh, std::vector<Id> edges, Real width, int steps)
        : mesh_{mesh}, edges_{std::move(edges)}, width_{width}, steps_{steps}
    {
        if (mesh.hollow())
        {
            out_.set_hollow();
        }
    }

    std::string run();
    Mesh take() { return std::move(out_); }

private:
    std::string prepare();
    std::string open_up(Id point);
    std::string slide(Meeting& m);
    std::string place_corners(Meeting& m);
    void draw_sections(Meeting& m) const;
    std::string flatten_open_end(Meeting& m) const;
    void close_up(Meeting& m);
    std::string add_faces();
    std::string add_strips();
    std::string add_patches();
    std::string add_flat_patch(const Patch& patch);
    std::string add_round_patch(const Patch& patch);
    void keep_marks();

    const Half& half(Id h) const { return mesh_.halves()[h]; }
    Real bend(Id edge) const;
    Vec3 normal_at(Id h) const; // of the face beside a half-edge, zero where there is none
    std::vector<Id> place_section(const Meeting& m, std::size_t i);
    Id start_of(Id h) const; // the point of `out` where what is left of a side starts
    Id end_of(Id h) const;

    const Mesh& mesh_;
    std::vector<Id> edges_;
    Real width_;
    int steps_;

    Mesh out_;
    std::vector<std::uint8_t> chosen_; // by edge
    std::vector<Id> touched_;          // points with a rounded edge, in order
    std::vector<Vec3> normals_;        // by face
    std::vector<Id> kept_;             // by point: the same one in `out_`, if it is still there
    // By half-edge out of a point, for its corner: its one or more new points, clockwise,
    // which is how the face runs.
    std::map<Id, std::vector<Id>> corner_;
    // By half-edge out of a point: the section of its strip there, from the face on its right
    // to the one on its left.
    std::map<Id, std::vector<Id>> profile_;
    std::vector<Patch> patches_;
};

std::string Rounding::prepare()
{
    if (edges_.empty())
    {
        return "Choose the edges first.";
    }
    if (!(width_ > 0.0))
    {
        return "The width has to be above 0.";
    }
    std::sort(edges_.begin(), edges_.end());
    edges_.erase(std::unique(edges_.begin(), edges_.end()), edges_.end());
    chosen_.assign(mesh_.marks().size(), 0);
    for (const Id e : edges_)
    {
        if (half(2 * e).face == none || half(2 * e + 1).face == none)
        {
            return "An edge with a face on one side only can't be rounded. Close the hole "
                   "first.";
        }
        chosen_[e] = 1;
        touched_.push_back(half(2 * e).point);
        touched_.push_back(half(2 * e + 1).point);
    }
    // At least the strips have to fit. The patches are counted as they are made.
    const std::size_t strips = edges_.size() * static_cast<std::size_t>(steps_);
    if (!has_room(out_, mesh_.edge_count() + strips, mesh_.face_count() + strips))
    {
        return no_room;
    }
    std::sort(touched_.begin(), touched_.end());
    touched_.erase(std::unique(touched_.begin(), touched_.end()), touched_.end());
    normals_.resize(mesh_.faces().size());
    for (Id f = 0; f < normals_.size(); ++f)
    {
        normals_[f] = mesh_.face_alive(f) ? mesh_.normal(f) : Vec3{};
    }
    kept_.assign(mesh_.points().size(), none);
    return {};
}

// By how much the faces of an edge turn, positive where the edge sticks out.
Real Rounding::bend(Id edge) const
{
    const Id h = 2 * edge;
    const Vec3 left = normals_[half(h).face];
    const Vec3 right = normals_[half(h + 1).face];
    const Vec3 along = mesh_.at(half(h + 1).point) - mesh_.at(half(h).point);
    const Real size = angle_between(left, right);
    return math::dot(math::cross(left, right), along) >= 0.0 ? size : -size;
}

Vec3 Rounding::normal_at(Id h) const
{
    return half(h).face != none ? normals_[half(h).face] : Vec3{};
}

// Edges that are not rounded: the point slides along those next to a rounded one.
std::string Rounding::slide(Meeting& m)
{
    const Vec3 at = mesh_.at(m.point);
    m.slid.assign(m.size(), none);
    for (std::size_t i = 0; i < m.size(); ++i)
    {
        if (m.rounded[i] != 0)
        {
            continue;
        }
        Real sum = 0.0;
        int count = 0;
        const std::array<std::pair<std::size_t, Id>, 2> beside{
            {{m.before(i), half(m.fan[m.before(i)]).face}, {m.after(i), half(m.fan[i]).face}}};
        for (const auto& [other, face] : beside)
        {
            if (m.rounded[other] == 0)
            {
                continue;
            }
            // How fast a walk along this edge leaves the rounded one inside this face.
            const Vec3 away = math::normalize(math::cross(normals_[face], m.along[other]));
            const Real rate = std::abs(math::dot(away, m.along[i]));
            if (rate < 0.05)
            {
                return too_sharp;
            }
            sum += width_ / rate;
            ++count;
        }
        if (count > 0)
        {
            m.slid[i] = out_.add_point(at + m.along[i] * (sum / count));
        }
    }
    if (std::count(m.slid.begin(), m.slid.end(), none) >
        static_cast<std::ptrdiff_t>(m.rounds.size()))
    {
        kept_[m.point] = out_.add_point(at); // an edge without a rounded one beside it
    }
    return {};
}

std::string Rounding::place_corners(Meeting& m)
{
    const Vec3 at = mesh_.at(m.point);
    m.turns.resize(m.size());
    for (std::size_t i = 0; i < m.size(); ++i)
    {
        const std::size_t j = m.after(i);
        if (m.rounded[i] != 0 && m.rounded[j] != 0)
        {
            const Vec3 n = normal_at(m.fan[i]);
            const Vec3 in1 = math::normalize(math::cross(n, m.along[i]));
            const Vec3 in2 = math::normalize(math::cross(m.along[j], n));
            const Real c = math::dot(in1, in2);
            if (c < -0.995)
            {
                return too_sharp;
            }
            // d . in1 = d . in2 = width
            m.turns[i] = {out_.add_point(at + (in1 + in2) * (width_ / (1.0 + c)))};
        }
        else if (m.rounded[i] != 0)
        {
            m.turns[i] = {m.slid[j]};
        }
        else if (m.rounded[j] != 0)
        {
            m.turns[i] = {m.slid[i]};
        }
        else
        {
            const Id first = m.slid[i] != none ? m.slid[i] : kept_[m.point];
            const Id second = m.slid[j] != none ? m.slid[j] : kept_[m.point];
            m.turns[i] =
                first == second ? std::vector<Id>{first} : std::vector<Id>{first, second};
        }
        corner_[m.fan[i]] = {m.turns[i].rbegin(), m.turns[i].rend()};
    }
    return {};
}

// The cross section of each strip at this point, without its two ends.
void Rounding::draw_sections(Meeting& m) const
{
    m.sections.resize(m.size());
    m.radii.assign(m.size(), 0.0);
    for (const std::size_t i : m.rounds)
    {
        const Vec3 a = out_.at(m.turns[m.before(i)].back());
        const Vec3 z = out_.at(m.turns[i].front());
        const Vec3 right = normals_[half(Mesh::twin(m.fan[i])).face];
        const Vec3 left = normals_[half(m.fan[i]).face];
        const Real turn = bend(Mesh::edge_of(m.fan[i]));
        const Real size = std::abs(turn);
        const Real r = size > 1e-6 ? width_ / std::tan(0.5 * turn) : 0.0;
        m.radii[i] = r;
        for (int s = 1; s < steps_; ++s)
        {
            const Real t = static_cast<Real>(s) / steps_;
            if (r == 0.0)
            {
                m.sections[i].push_back(a + (z - a) * t);
                continue;
            }
            // The normal turns evenly from one face to the other (Shoemake 1985).
            const Vec3 n = (right * std::sin((1.0 - t) * size) + left * std::sin(t * size)) /
                           std::sin(size);
            m.sections[i].push_back((a - right * r) * (1.0 - t) + (z - left * r) * t + n * r);
        }
    }
}

// The end of a strip at the open middle of a half model stays in the plane of the two open
// edges there, so that Mirror can join it.
std::string Rounding::flatten_open_end(Meeting& m) const
{
    const Vec3 across = math::cross(m.along[0], m.along[2]);
    const Vec3 flat = math::normalize(across);
    if (math::length(across) < 0.02 || std::abs(math::dot(flat, m.along[1])) < 0.05)
    {
        return at_a_hole;
    }
    const Vec3 at = mesh_.at(m.point);
    for (Vec3& v : m.sections[1])
    {
        v += m.along[1] * (math::dot(at - v, flat) / math::dot(m.along[1], flat));
    }
    return {};
}

std::vector<Id> Rounding::place_section(const Meeting& m, std::size_t i)
{
    std::vector<Id> line{m.turns[m.before(i)].back()};
    for (const Vec3& v : m.sections[i])
    {
        line.push_back(out_.add_point(v));
    }
    line.push_back(m.turns[i].front());
    return line;
}

// What lies between the strips at this point: nothing, a face that takes the end of a strip,
// or a patch.
void Rounding::close_up(Meeting& m)
{
    const std::vector<std::size_t>& r = m.rounds;
    if (r.size() == 2 && m.is_one_point(r[0], r[1]) && m.is_one_point(r[1], r[0]))
    {
        // The strip runs on. Both sides share one section.
        std::vector<Vec3>& section = m.sections[r[0]];
        const std::vector<Vec3>& other = m.sections[r[1]];
        for (std::size_t s = 0; s < section.size(); ++s)
        {
            section[s] = (section[s] + other[other.size() - 1 - s]) * 0.5;
        }
        const std::vector<Id> line = place_section(m, r[0]);
        profile_[m.fan[r[0]]] = line;
        profile_[m.fan[r[1]]] = {line.rbegin(), line.rend()};
        return;
    }
    Patch patch;
    patch.material = mesh_.faces()[half(m.fan[0]).face].material;
    const auto push = [&](Id q) {
        if (patch.ring.empty() || patch.ring.back() != q)
        {
            patch.ring.push_back(q);
        }
    };
    for (std::size_t i = 0; i < m.size(); ++i)
    {
        if (m.rounded[i] != 0)
        {
            const std::vector<Id> line = place_section(m, i);
            profile_[m.fan[i]] = line;
            std::for_each(line.begin(), line.end(), push);
        }
        std::for_each(m.turns[i].begin(), m.turns[i].end(), push);
    }
    while (patch.ring.size() > 1 && patch.ring.front() == patch.ring.back())
    {
        patch.ring.pop_back();
    }
    if (r.size() == 1 && m.size() == 3)
    {
        // The face across from the strip takes its end: the corner between the two others. A
        // section runs clockwise there, as the face does.
        corner_[m.fan[m.after(r[0])]] = profile_[m.fan[r[0]]];
        return;
    }
    patch.blunt = r.size() == 1;
    if (r.size() == 3 && m.is_one_point(r[0], r[1]) && m.is_one_point(r[1], r[2]) &&
        m.is_one_point(r[2], r[0]))
    {
        patch.triangle = steps_ > 1;
        // The ring starts at the first strip, so that it has three equal sides.
        const Id start = m.turns[m.before(r[0])].back();
        std::rotate(patch.ring.begin(), std::find(patch.ring.begin(), patch.ring.end(), start),
                    patch.ring.end());
        for (std::size_t s = 0; s < 3; ++s)
        {
            patch.normals[s] = normals_[half(m.fan[m.before(r[s])]).face];
            patch.radii[s] = m.radii[r[s]];
        }
    }
    patches_.push_back(std::move(patch));
}

std::string Rounding::open_up(Id point)
{
    Meeting m;
    m.point = point;
    m.fan = mesh_.around(point);
    for (std::size_t i = 0; i < m.size(); ++i)
    {
        const Vec3 to = mesh_.at(half(Mesh::twin(m.fan[i])).point);
        m.along.push_back(math::normalize(to - mesh_.at(point)));
        m.rounded.push_back(chosen_[Mesh::edge_of(m.fan[i])]);
        if (m.rounded[i] != 0)
        {
            m.rounds.push_back(i);
        }
    }
    // On a half model an edge may end at the open middle, if it is the only one between the
    // two open edges there.
    m.open = m.size() != 0 && half(Mesh::twin(m.fan.front())).face == none;
    if (m.size() == 0 || (m.open && (m.size() != 3 || m.rounded[1] == 0)))
    {
        return at_a_hole;
    }
    std::string problem = slide(m);
    problem = problem.empty() ? place_corners(m) : problem;
    if (!problem.empty())
    {
        return problem;
    }
    draw_sections(m);
    if (m.open)
    {
        problem = flatten_open_end(m);
        if (!problem.empty())
        {
            return problem;
        }
    }
    close_up(m);
    return {};
}

Id Rounding::start_of(Id h) const
{
    const auto it = corner_.find(h);
    return it == corner_.end() ? kept_[half(h).point] : it->second.back();
}

Id Rounding::end_of(Id h) const
{
    const Id next = half(h).next;
    const auto it = corner_.find(next);
    return it == corner_.end() ? kept_[half(next).point] : it->second.front();
}

// The faces that were there, with their new corners.
std::string Rounding::add_faces()
{
    for (Id f = 0; f < mesh_.faces().size(); ++f)
    {
        if (!mesh_.face_alive(f))
        {
            continue;
        }
        const std::vector<Id> halves = mesh_.loop(f);
        std::vector<Id> ring;
        for (const Id h : halves)
        {
            const auto it = corner_.find(h);
            if (it == corner_.end())
            {
                ring.push_back(kept_[half(h).point]);
            }
            else
            {
                ring.insert(ring.end(), it->second.begin(), it->second.end());
            }
        }
        for (const Id h : halves)
        {
            const Vec3 is = out_.at(end_of(h)) - out_.at(start_of(h));
            const Vec3 was = mesh_.at(half(half(h).next).point) - mesh_.at(half(h).point);
            if (!(math::dot(is, was) > 1e-6 * math::length_squared(was)))
            {
                return "The rounding of " + in_millimeters(width_) +
                       " is too wide for an edge that is only " +
                       in_millimeters(math::length(was)) + " long.";
            }
        }
        if (ring.size() > max_corners && ring.size() > halves.size())
        {
            return too_many_corners;
        }
        if (out_.add_face(ring, mesh_.faces()[f].material) == none)
        {
            return "The rounding would fold a face onto itself.";
        }
    }
    return {};
}

std::string Rounding::add_strips()
{
    for (const Id e : edges_)
    {
        const std::vector<Id>& p = profile_.at(2 * e);
        const std::vector<Id>& q = profile_.at(2 * e + 1);
        const std::uint8_t material = mesh_.faces()[half(2 * e).face].material;
        const std::size_t n = p.size() - 1;
        if (!has_room(out_, 2 * n + 1, n))
        {
            return no_room;
        }
        for (std::size_t s = 0; s < n; ++s)
        {
            if (out_.add_face(std::array{p[s + 1], p[s], q[n - s], q[n - s - 1]}, material) ==
                none)
            {
                return folds_over;
            }
        }
    }
    return {};
}

std::string Rounding::add_flat_patch(const Patch& patch)
{
    const std::size_t n = patch.ring.size();
    Vec3 middle{};
    for (const Id q : patch.ring)
    {
        middle += out_.at(q) / static_cast<Real>(n);
    }
    Vec3 area{};
    for (std::size_t i = 0; i < n; ++i)
    {
        area += math::cross(out_.at(patch.ring[i]) - middle,
                            out_.at(patch.ring[(i + 1) % n]) - middle);
    }
    const Vec3 up = math::normalize(area);
    Real off = 0.0;
    for (const Id q : patch.ring)
    {
        off = std::max(off, std::abs(math::dot(out_.at(q) - middle, up)));
    }
    if (!has_room(out_, 2 * n, n))
    {
        return no_room;
    }
    if (patch.blunt || off < 0.02 * width_ || n == 3)
    {
        return out_.add_face(patch.ring, patch.material) == none ? unclosed : std::string{};
    }
    const Id center = out_.add_point(middle);
    for (std::size_t i = 0; i < n; ++i)
    {
        if (out_.add_face(std::array{patch.ring[i], patch.ring[(i + 1) % n], center},
                          patch.material) == none)
        {
            return unclosed;
        }
    }
    return {};
}

// Three sides of n steps each. Row i has n + 1 - i points, from the third side to the second.
std::string Rounding::add_round_patch(const Patch& patch)
{
    const auto n = static_cast<std::size_t>(steps_);
    if (!has_room(out_, 3 * n * n, n * n))
    {
        return no_room;
    }
    const auto side = [&](std::size_t which, std::size_t s) {
        return patch.ring[(which * n + s) % (3 * n)];
    };
    const auto on = [&](std::size_t which, std::size_t s) { return out_.at(side(which, s)); };
    const auto between = [](const Vec3& from, const Vec3& to, std::size_t part,
                            std::size_t whole) {
        return from + (to - from) * (static_cast<Real>(part) / static_cast<Real>(whole));
    };
    const Vec3 a = on(0, 0);
    const Vec3 b = on(1, 0);
    const Vec3 c = on(2, 0);
    const Real r = (patch.radii[0] + patch.radii[1] + patch.radii[2]) / 3.0;
    const bool ball = std::abs(patch.radii[0] - r) + std::abs(patch.radii[1] - r) +
                          std::abs(patch.radii[2] - r) <
                      1e-6 * std::abs(r);
    // A point inside, by its shares of the three corners.
    const auto inner = [&](std::size_t i, std::size_t j) {
        const Real w = static_cast<Real>(i) / static_cast<Real>(n);
        const Real v = static_cast<Real>(j) / static_cast<Real>(n);
        const Real u = 1.0 - v - w;
        if (ball)
        {
            const Vec3 center = (a - patch.normals[0] * r) * u +
                                (b - patch.normals[1] * r) * v + (c - patch.normals[2] * r) * w;
            return center + math::normalize(patch.normals[0] * u + patch.normals[1] * v +
                                            patch.normals[2] * w) *
                                r;
        }
        // Straight lines between the sides in three directions, blended (after Barnhill,
        // Birkhoff and Gordon 1973).
        const std::size_t m = n - i - j;
        return (between(on(2, n - i), on(1, i), j, n - i) +
                between(on(0, j), on(1, n - j), i, n - j) +
                between(on(0, n - m), on(2, m), i, n - m) - (a * u + b * v + c * w)) *
               0.5;
    };
    std::vector<std::vector<Id>> row(n + 1);
    for (std::size_t i = 0; i <= n; ++i)
    {
        for (std::size_t j = 0; i + j <= n; ++j)
        {
            row[i].push_back(i == 0       ? side(0, j)
                             : i + j == n ? side(1, i)
                             : j == 0     ? side(2, n - i)
                                          : out_.add_point(inner(i, j)));
        }
    }
    for (std::size_t i = 0; i < n; ++i)
    {
        for (std::size_t j = 0; i + j < n; ++j)
        {
            if (out_.add_face(std::array{row[i][j], row[i][j + 1], row[i + 1][j]},
                              patch.material) == none)
            {
                return unclosed;
            }
            if (i + j + 1 < n &&
                out_.add_face(std::array{row[i][j + 1], row[i + 1][j + 1], row[i + 1][j]},
                              patch.material) == none)
            {
                return unclosed;
            }
        }
    }
    return {};
}

std::string Rounding::add_patches()
{
    for (const Patch& patch : patches_)
    {
        std::string problem = patch.triangle ? add_round_patch(patch) : add_flat_patch(patch);
        if (!problem.empty())
        {
            return problem;
        }
    }
    return {};
}

// Marks of the edges that are left.
void Rounding::keep_marks()
{
    for (Id e = 0; e < mesh_.marks().size(); ++e)
    {
        if (!mesh_.edge_alive(e) || chosen_[e] != 0 || mesh_.marks()[e] == Mark{})
        {
            continue;
        }
        const Id h = half(2 * e).face != none ? 2 * e : 2 * e + 1;
        const Id left = out_.find(start_of(h), end_of(h));
        if (left != none)
        {
            out_.set_mark(Mesh::edge_of(left), mesh_.marks()[e]);
        }
    }
}

std::string Rounding::run()
{
    std::string problem = prepare();
    for (std::size_t i = 0; i < touched_.size() && problem.empty(); ++i)
    {
        problem = open_up(touched_[i]);
    }
    if (!problem.empty())
    {
        return problem;
    }
    // Points no rounded edge touches stay.
    std::vector<bool> opened(kept_.size(), false);
    for (const Id p : touched_)
    {
        opened[p] = true;
    }
    for (Id p = 0; p < kept_.size(); ++p)
    {
        if (mesh_.point_alive(p) && !opened[p])
        {
            kept_[p] = out_.add_point(mesh_.at(p));
        }
    }
    problem = add_faces();
    problem = problem.empty() ? add_strips() : problem;
    problem = problem.empty() ? add_patches() : problem;
    if (!problem.empty())
    {
        return problem;
    }
    // Beside a narrow face the last triangle of a rounding can lie flat on its neighbor.
    if (flat_folds(out_) > flat_folds(mesh_))
    {
        return folds_over;
    }
    keep_marks();
    return all_in_reach(out_) ? std::string{} : out_of_reach;
}
} // namespace

std::string round_edges(Mesh& mesh, std::vector<Id> edges, Real width, int steps)
{
    Rounding rounding{mesh, std::move(edges), width, steps};
    std::string problem = rounding.run();
    if (problem.empty())
    {
        mesh = rounding.take();
    }
    return problem;
}
} // namespace malloy::model::detail
