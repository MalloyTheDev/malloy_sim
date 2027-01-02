#include "road_look.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "road_shaders.hpp"
#include "world_shaders.hpp"

namespace viewer
{
namespace
{
constexpr float far_tree = 90.0F; // m: from here on a tree is drawn with few triangles

void free_mesh(Mesh& mesh)
{
    if (mesh.vertexCount > 0)
    {
        UnloadMesh(mesh);
        mesh = Mesh{};
    }
}
} // namespace

bool RoadLook::start()
{
    using namespace shaders;
    const std::string head = std::string{version} + noise + day;
    if (!sky_.load(std::string{version} + whole_vertex, head + day_fragment) ||
        !outdoors_.load(std::string{version} + outdoors_vertex, head + outdoors_fragment))
    {
        return false;
    }
    car_ = uploaded(car_shape());
    wheel_ = uploaded(wheel_shape());
    crown_ = uploaded(crown_shape(true));
    far_crown_ = uploaded(crown_shape(false));
    trunk_ = uploaded(trunk_shape());
    return true;
}

void RoadLook::unload()
{
    sky_.unload();
    outdoors_.unload();
    for (Mesh* mesh : {&car_, &wheel_, &crown_, &far_crown_, &trunk_})
    {
        free_mesh(*mesh);
    }
    drop_land();
}

void RoadLook::drop_land()
{
    for (Mesh* mesh : {&ground_, &road_, &fittings_})
    {
        free_mesh(*mesh);
    }
    made_ = 0;
}

void RoadLook::take(const Land& land)
{
    if (made_ == land.made)
    {
        return;
    }
    drop_land();
    ground_ = uploaded(land.ground);
    road_ = uploaded(land.road);
    fittings_ = uploaded(land.fittings);
    made_ = land.made;
}

// Everything there is, and where. The land comes last, since a car and the trees hide some
// of it.
std::vector<RoadLook::Piece> RoadLook::pieces(const WorldPicture& picture, const View& view) const
{
    std::vector<Piece> all;
    const float meter = picture.meter;
    const Vector3 size{meter, meter, meter};
    for (const Car& car : picture.cars)
    {
        const Quaternion turn = turn_of(car.turn);
        all.push_back({&car_, placed(size, turn, vec(car.at)), 5, color_of(car.color)});
        for (const float x : {front_axle, rear_axle})
        {
            for (const float side : {wheel_side, -wheel_side})
            {
                const Vector3 hub = Vector3Add(
                    vec(car.at),
                    Vector3Scale(Vector3RotateByQuaternion(Vector3{x, side, wheel_radius}, turn),
                                 meter));
                const Quaternion rolled = QuaternionMultiply(
                    turn, QuaternionFromAxisAngle(Vector3{0.0F, 1.0F, 0.0F}, car.rolled));
                all.push_back({&wheel_,
                               placed(Vector3{wheel_radius * meter, wheel_half_width * meter,
                                              wheel_radius * meter},
                                      rolled, hub),
                               6, Vector3{1.0F, 1.0F, 1.0F}});
            }
        }
    }
    const Vector3 base = vec(picture.land_at);
    for (const Tree& tree : picture.land->trees)
    {
        const Vector3 at = Vector3Add(base, Vector3Scale(Vector3{tree.x, tree.y, tree.z}, meter));
        const float away = Vector3Distance(at, view.eye) / meter;
        if (away < 1.2F * tree.height)
        {
            continue; // it would stand before the eye
        }
        const float tall = tree.height * meter;
        const Matrix where =
            placed(Vector3{tall, tall, tall},
                   QuaternionFromAxisAngle(Vector3{0.0F, 0.0F, 1.0F}, tree.turn), at);
        all.push_back({away < far_tree ? &crown_ : &far_crown_, where, 3,
                       Vector3Lerp(Vector3{0.030F, 0.085F, 0.016F}, Vector3{0.085F, 0.150F, 0.028F},
                                   tree.shade)});
        all.push_back({&trunk_, where, 4, Vector3{0.115F, 0.075F, 0.045F}});
    }
    const Matrix land = placed(size, QuaternionIdentity(), base);
    all.push_back({&fittings_, land, 2, Vector3{0.74F, 0.75F, 0.75F}});
    all.push_back({&road_, land, 1, Vector3{}});
    all.push_back({&ground_, land, 0, Vector3{}});
    return all;
}

Matrix RoadLook::draw_shadows(const WorldPicture& picture, const View& view, const Shading& depth,
                              Material& material)
{
    take(*picture.land);
    // Around what is looked at, and wider from farther away, up to where nobody sees them.
    const float meter = picture.meter;
    const float reach = std::clamp(Vector3Length(view.eye) * 1.1F, 5.0F * meter, 90.0F * meter);
    const Vector3 light_at = vec(picture.to_light);
    const float deep = reach + 60.0F * meter;
    const Matrix from_light =
        MatrixLookAt(Vector3Scale(light_at, deep), Vector3{}, Vector3{0.0F, 0.0F, 1.0F});
    const Matrix projection = MatrixOrtho(-reach, reach, -reach, reach, 0.05 * meter,
                                          static_cast<double>(2.0F * deep));
    rlSetMatrixModelview(from_light);
    rlSetMatrixProjection(projection);
    Shading program = depth;
    const Vector3 away_from_middle{};
    for (const Piece& piece : pieces(picture, view))
    {
        const Vector3 at{piece.at.m12, piece.at.m13, piece.at.m14};
        const bool land = piece.surface <= 1;
        const bool tree = piece.surface == 3 || piece.surface == 4;
        if (!land && !(tree && Vector3Distance(at, away_from_middle) > 2.0F * reach))
        {
            draw_mesh(material, program, *piece.mesh, piece.at);
        }
    }
    return MatrixMultiply(from_light, projection);
}

void RoadLook::draw(const WorldPicture& picture, const View& view, const Matrix& light_matrix,
                    unsigned int shadow_map, unsigned int whole, Material& material)
{
    take(*picture.land);
    rlDisableDepthTest();
    rlDisableBackfaceCulling();
    rlDisableColorBlend();
    sky_.set("from_screen", MatrixInvert(view.both));
    sky_.set("eye", view.eye);
    sky_.set("to_light", vec(picture.to_light));
    rlEnableShader(sky_.id());
    rlEnableVertexArray(whole);
    rlDrawVertexArray(0, 3);
    rlDisableVertexArray();
    rlDisableShader();

    rlEnableDepthTest();
    rlEnableDepthMask();
    rlEnableBackfaceCulling();
    rlSetMatrixModelview(view.view);
    rlSetMatrixProjection(view.projection);
    outdoors_.set("eye", view.eye);
    outdoors_.set("to_light", vec(picture.to_light));
    outdoors_.set("light_matrix", light_matrix);
    outdoors_.set("texel", 1.0F / static_cast<float>(shadow_size));
    outdoors_.set("meter", picture.meter);
    outdoors_.set("half_width", static_cast<float>(picture.land->half_width));
    outdoors_.set("lanes", static_cast<float>(picture.land->lanes));
    outdoors_.set("clear_to", static_cast<float>(picture.land->reach * 0.5625)); // 900 m from near by
    for (const Piece& piece : pieces(picture, view))
    {
        outdoors_.set("surface", piece.surface);
        outdoors_.set("tint", piece.tint);
        draw_mesh(material, outdoors_, *piece.mesh, piece.at, {}, "shadow_map", shadow_map);
    }
}
} // namespace viewer
