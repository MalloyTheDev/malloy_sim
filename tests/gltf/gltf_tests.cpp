#include <iostream>

#include "gltf/tests.hpp"

int main()
{
    int failed = 0;
    const auto run = [&](const char* name, int (*test)())
    {
        if (test() != 0)
        {
            std::cerr << name << " failed\n";
            ++failed;
        }
    };
    run("known answers", gltf_test::known_answers);
    run("how points are stored", gltf_test::ways_to_store);
    run("looks", gltf_test::looks);
    run("refusals", gltf_test::refusals);
    run("solids", gltf_test::solids);
    run("pictures", gltf_test::pictures);
    run("damage", gltf_test::damage);
    run("files by chance", gltf_test::random_files);
    run("edges", gltf_test::edges);
    run("in a scene", gltf_test::in_a_scene);
    if (failed == 0)
    {
        std::cout << "All glTF tests passed.\n";
    }
    return failed;
}
