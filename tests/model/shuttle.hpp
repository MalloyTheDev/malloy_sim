#pragma once

#include <string>
#include <vector>

#include <malloy/model/model.hpp>

namespace model_tests
{
// A whole model: a small cargo shuttle, its left half made by hand. x forward, y left, z up,
// meters. Materials as in `densities`: a hull of aluminum, a steel engine and glass.
struct Shuttle
{
    std::vector<malloy::model::Step> steps;
    std::vector<malloy::model::Modifier> stack; // Mirror, Round edges, Hollow
    std::string problem;                        // of the first step that was refused
};

Shuttle make_shuttle();

// The hand-made half.
malloy::model::Mesh half_shuttle();
// And what the three modifiers make of it. 4,268 faces.
malloy::model::Mesh whole_shuttle();
} // namespace model_tests
