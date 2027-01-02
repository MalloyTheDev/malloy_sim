#pragma once

#include <cstdint>
#include <map>
#include <span>
#include <string>
#include <vector>

#include <malloy/math/vec3.hpp>
#include <malloy/rigid/mass_properties3d.hpp>
#include <malloy/scene/scene.hpp>

// The files of the models of a scene (ADR 0031). They lie in the folder `models` beside the
// scene file, and the scene knows each by its SHA-256. What is in one is for whoever reads it
// (malloy_gltf) and is not looked into here.
//
// Both the scene file and that folder can be a stranger's. Nothing outside the folder is read
// or written: a name that could lead out of it is refused, and so are a folder and a file that
// are links.
//
// A problem is a sentence or two for the person, and empty when there is none. Paths are UTF-8.
namespace malloy::scene
{
// SHA-256 (FIPS 180-4) of some bytes, as 64 digits from 0 to 9 and a to f.
std::string sha256(std::span<const std::uint8_t> bytes);

// A name for the file of a model that somebody picked, which ModelFile::file can have:
// "Space ship.glb" gives "Space ship-3f2a9c01.glb", with the start of its hash, so that two
// files that differ do not get one name. The picked name can be a whole path.
std::string file_name_for(const std::string& picked_name, const std::string& hash);

// The contents of files by their hash.
using ModelBytes = std::map<std::string, std::span<const std::uint8_t>>;

// Puts the files of these models (models_in_use()) into the folder beside the scene file, which
// need not be there yet. What is there already with the right contents stays, and a file with
// other contents is never written over. Each goes to another name first and then gets its own.
// Everything is looked at before anything is written, and that reads the files that are there.
//
// `bytes` has what the caller has open. For a scene saved into another folder that has to be
// all of them, and it does not matter when there are more.
//
// Save the files first and then the scene, so that no scene stands there without them.
std::string save_models(const std::string& scene_path, const std::vector<ModelFile>& models,
                        const ModelBytes& bytes);

// The contents of the file of a model, when it is the one that the scene was made with.
struct OpenedModel
{
    std::vector<std::uint8_t> bytes;
    std::string problem; // why there are none, else empty

    bool ok() const { return problem.empty(); }
};
OpenedModel open_model(const std::string& scene_path, const ModelFile& model);

// --- From a model to a body ---

// An object for Add, and what it is drawn as.
struct ModelBody
{
    scenario::Object object;
    Shown shown;
    std::string problem; // why there is none, else empty

    bool ok() const { return problem.empty(); }
};

// A body of a model, or of some parts of it, at rest and standing as it was drawn. `properties`
// are its mass, its balance point and how hard it is to turn, and `points` are all its points,
// both in the scaled model. `place` is where the model's own 0, 0, 0 comes to stand.
//
// It touches as one box around its balance point, along its own axes and just large enough to
// hold all the points. So a lopsided model has a box that reaches past it on the light side.
// A flat one gets a box at least a thousandth as thick as it is wide.
//
// Whether the scene has that model, and whether the parts are in order, is asked when the body
// is added.
ModelBody make_body(const rigid::MassProperties3D& properties, std::span<const math::Vec3> points,
                    Id model, std::vector<std::uint32_t> parts, const math::Vec3& place);
} // namespace malloy::scene
