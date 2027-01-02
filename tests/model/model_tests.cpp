#include "helpers.hpp"

#include <cstdint>
#include <cstdlib>
#include <iostream>

int exact_side_tests(); // each in the file of its name
int known_answers_tests();
int tools_tests();
int rounding_tests();
int modifiers_tests();
int check_tests();
int overlap_tests();
int nearly_tests();
int tidy_tests();
int replay_tests();
int judging_tests();
int refusals_tests();
int world_tests();
int random_tests(int runs, std::uint64_t seed);

// With two numbers, only random use: how many models, and where to begin. CTest gives none and
// gets a short one.
int main(int argc, char** argv)
{
    if (argc == 3)
    {
        return random_tests(std::atoi(argv[1]), std::strtoull(argv[2], nullptr, 10));
    }
    if (exact_side_tests() != 0 || known_answers_tests() != 0 || tools_tests() != 0 ||
        rounding_tests() != 0 || modifiers_tests() != 0 || check_tests() != 0 ||
        overlap_tests() != 0 || nearly_tests() != 0 || tidy_tests() != 0 ||
        replay_tests() != 0 || judging_tests() != 0 || refusals_tests() != 0 ||
        world_tests() != 0 || random_tests(30, 1) != 0 || model_tests::failures() != 0)
    {
        return 1;
    }
    std::cout << "malloy_model_tests passed\n";
    return 0;
}
