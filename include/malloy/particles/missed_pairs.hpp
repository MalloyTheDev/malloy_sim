#pragma once

#include <cstddef>
#include <cstdint>

namespace malloy::particles
{
// Pairs that passed through each other inside one step without colliding, since
// the run began (issue #90). Contacts are looked for only at step boundaries, so
// a pair that moves too far in a step can be missed; the step still returns Ok.
// docs/04 gives the exact rule and what it leaves out. Above 0, use a smaller
// dt. 0 is not proof that none was missed.
struct MissedPairs
{
    std::uint64_t count{0};      // one per pair per step
    std::uint64_t first_step{0}; // counted from 1; 0 when there is none
    std::size_t first_a{0};      // the lower index of the first pair, in that step
    std::size_t first_b{0};

    // One more, by the pair (a, b) in `step`. The first one is kept.
    void add(std::uint64_t step, std::size_t a, std::size_t b)
    {
        if (count == 0)
        {
            first_step = step;
            first_a = a;
            first_b = b;
        }
        ++count;
    }
};
} // namespace malloy::particles
