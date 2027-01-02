#include <malloy/pipes/detail/order.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <queue>
#include <utility>

namespace malloy::pipes::detail
{
using math::Real;

Order::Order(const std::vector<Vessel>& vessels, const std::vector<Pipe>& pipes)
    : turn_(vessels.size(), kNone),
      places_(pipes.size())
{
    const auto unknown = [&](std::size_t vessel)
    { return vessel != kOutside && vessels[vessel].kind != VesselKind::Lake; };

    std::vector<std::vector<std::size_t>> near(vessels.size()); // sorted, no doubles
    for (const Pipe& pipe : pipes)
    {
        if (unknown(pipe.from.vessel) && unknown(pipe.to.vessel))
        {
            near[pipe.from.vessel].push_back(pipe.to.vessel);
            near[pipe.to.vessel].push_back(pipe.from.vessel);
        }
    }
    // The vessel with the fewest neighbors goes next, and joins those to each other. Ties go to
    // the lower index, so the order is always the same.
    using Entry = std::pair<std::size_t, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<>> queue;
    for (std::size_t n = 0; n < vessels.size(); ++n)
    {
        std::sort(near[n].begin(), near[n].end());
        near[n].erase(std::unique(near[n].begin(), near[n].end()), near[n].end());
        if (unknown(n))
        {
            queue.emplace(near[n].size(), n);
        }
    }
    std::vector<std::size_t> merged;
    while (!queue.empty())
    {
        const auto [count, n] = queue.top();
        queue.pop();
        if (turn_[n] != kNone || count != near[n].size())
        {
            continue; // an old entry
        }
        turn_[n] = vessels_.size();
        vessels_.push_back(n);
        for (const std::size_t other : near[n])
        {
            merged.clear();
            std::set_union(near[other].begin(), near[other].end(), near[n].begin(), near[n].end(),
                           std::back_inserter(merged));
            std::erase_if(merged, [&](std::size_t m) { return m == n || m == other; });
            near[other] = merged;
            queue.emplace(near[other].size(), other);
        }
    }
    // near[n] is now what was still there when n went.
    start_.push_back(0);
    for (const std::size_t n : vessels_)
    {
        const auto begin = static_cast<std::ptrdiff_t>(after_.size());
        for (const std::size_t other : near[n])
        {
            after_.push_back(turn_[other]);
        }
        std::sort(after_.begin() + begin, after_.end());
        cost_ += std::uint64_t{near[n].size()} * (near[n].size() + 1) + 1;
        start_.push_back(after_.size());
    }
    for (std::size_t p = 0; p < pipes.size(); ++p)
    {
        if (unknown(pipes[p].from.vessel) && unknown(pipes[p].to.vessel))
        {
            const std::size_t from = turn_[pipes[p].from.vessel];
            const std::size_t to = turn_[pipes[p].to.vessel];
            const std::size_t first = std::min(from, to);
            const auto begin = after_.begin() + static_cast<std::ptrdiff_t>(start_[first]);
            const auto end = after_.begin() + static_cast<std::ptrdiff_t>(start_[first + 1]);
            places_[p].slot = static_cast<std::size_t>(
                std::lower_bound(begin, end, std::max(from, to)) - after_.begin());
            places_[p].from_first = from < to;
        }
    }
}

void Order::Matrix::clear(std::size_t slots, std::size_t vessels)
{
    first.assign(slots, 0.0);
    second.assign(slots, 0.0);
    excess.assign(vessels, 0.0);
}

void Order::factor(Matrix& m) const
{
    m.pivot.resize(vessels_.size());
    for (std::size_t k = 0; k < vessels_.size(); ++k)
    {
        const Real excess = m.excess[vessels_[k]];
        Real pivot = excess;
        for (std::size_t s = start_[k]; s < start_[k + 1]; ++s)
        {
            pivot += m.second[s]; // the entries below the diagonal in column k
        }
        m.pivot[k] = pivot;
        if (!(pivot > Real{0}))
        {
            // Its column is empty, and its head will be given. Its row stays as it is, so the
            // others keep what they give to it.
            for (std::size_t s = start_[k]; s < start_[k + 1]; ++s)
            {
                m.excess[vessels_[after_[s]]] += m.first[s];
            }
            continue;
        }
        for (std::size_t s = start_[k]; s < start_[k + 1]; ++s)
        {
            const std::size_t i = after_[s];
            const Real across = m.first[s] / pivot;
            const Real down = m.second[s] / pivot;
            m.excess[vessels_[i]] += excess * across;
            std::size_t target = start_[i];
            for (std::size_t other = s + 1; other < start_[k + 1]; ++other)
            {
                while (after_[target] != after_[other])
                {
                    ++target;
                }
                m.first[target] += down * m.first[other];
                m.second[target] += across * m.second[other];
            }
        }
    }
}

bool Order::solve(const Matrix& m, std::vector<Real>& x, Real kick, Real small,
                  std::vector<Real> sizes) const
{
    for (std::size_t k = 0; k < vessels_.size(); ++k)
    {
        if (m.pivot[k] > Real{0})
        {
            Real& here = x[vessels_[k]];
            here /= m.pivot[k];
            for (std::size_t s = start_[k]; s < start_[k + 1]; ++s)
            {
                x[vessels_[after_[s]]] += m.second[s] * here;
                sizes[vessels_[after_[s]]] += m.second[s] * sizes[vessels_[k]] / m.pivot[k];
            }
        }
    }
    bool stuck = false;
    for (std::size_t k = vessels_.size(); k-- > 0;)
    {
        Real sum = 0;
        Real size = sizes[vessels_[k]];
        for (std::size_t s = start_[k]; s < start_[k + 1]; ++s)
        {
            const Real part = m.first[s] * x[vessels_[after_[s]]];
            sum += part;
            size += std::abs(part);
        }
        Real& here = x[vessels_[k]];
        if (m.pivot[k] > Real{0})
        {
            here += sum / m.pivot[k];
            continue;
        }
        // No head of this vessel changes what comes into it.
        const Real left = here + sum;
        const bool counts = std::abs(left) > small * size;
        here = counts ? std::copysign(kick, left) : Real{0};
        stuck = stuck || counts;
    }
    return stuck;
}
} // namespace malloy::pipes::detail
