#include "world_look.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <initializer_list>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "gl_parts.hpp"
#include "road_look.hpp"
#include "world_shaders.hpp"

namespace viewer
{
namespace
{
constexpr int fine_map = 512;  // pixels along a side of a world's map
constexpr int rough_map = 64;  // for one that is small on screen
constexpr int star_count = 52000;
constexpr std::size_t many_balls = 250; // from here on all are drawn in one call
constexpr std::size_t glow_levels = 5;
constexpr int one_minus_source_alpha = 0x0303; // OpenGL's names for blending
constexpr int add = 0x8006;

// A fixed sequence of numbers in [0, 1), the same on every computer, so the stars
// are the same stars.
class Sequence
{
public:
    float next()
    {
        state_ = state_ * 1664525U + 1013904223U;
        return static_cast<float>(state_ >> 8U) / 16777216.0F;
    }

private:
    unsigned int state_{20270101U};
};

// Something to draw into: a picture, its depths, or both.
struct Target
{
    unsigned int frame{0};
    unsigned int color{0};
    unsigned int depth{0};
    int width{0};
    int height{0};

    bool make(int w, int h, bool wide_range, bool with_depth)
    {
        unload();
        width = std::max(w, 1);
        height = std::max(h, 1);
        frame = rlLoadFramebuffer();
        color = rlLoadTexture(nullptr, width, height,
                              wide_range ? RL_PIXELFORMAT_UNCOMPRESSED_R16G16B16A16
                                         : RL_PIXELFORMAT_UNCOMPRESSED_R8G8B8A8,
                              1);
        if (frame == 0 || color == 0)
        {
            unload();
            return false;
        }
        rlTextureParameters(color, RL_TEXTURE_MIN_FILTER, RL_TEXTURE_FILTER_LINEAR);
        rlTextureParameters(color, RL_TEXTURE_MAG_FILTER, RL_TEXTURE_FILTER_LINEAR);
        rlTextureParameters(color, RL_TEXTURE_WRAP_S, RL_TEXTURE_WRAP_CLAMP);
        rlTextureParameters(color, RL_TEXTURE_WRAP_T, RL_TEXTURE_WRAP_CLAMP);
        rlFramebufferAttach(frame, color, RL_ATTACHMENT_COLOR_CHANNEL0,
                            RL_ATTACHMENT_TEXTURE2D, 0);
        if (with_depth)
        {
            depth = rlLoadTextureDepth(width, height, false);
            rlFramebufferAttach(frame, depth, RL_ATTACHMENT_DEPTH, RL_ATTACHMENT_TEXTURE2D, 0);
        }
        const bool complete = rlFramebufferComplete(frame);
        rlDisableFramebuffer();
        if (!complete)
        {
            unload();
        }
        return complete;
    }

    void use() const
    {
        rlEnableFramebuffer(frame);
        rlViewport(0, 0, width, height);
    }

    void unload()
    {
        // The frame first: raylib deletes a depth picture together with the frame
        // it is attached to.
        if (frame != 0)
        {
            rlUnloadFramebuffer(frame);
        }
        if (color != 0)
        {
            rlUnloadTexture(color);
        }
        *this = Target{};
    }
};

// A ball of radius 1 with its poles on z, as the maps of a world have them.
Shape ball_shape(int rings, int slices)
{
    Shape shape;
    for (int j = 0; j <= rings; ++j)
    {
        const float down = PI * static_cast<float>(j) / static_cast<float>(rings);
        for (int i = 0; i <= slices; ++i)
        {
            const float round = 2.0F * PI * static_cast<float>(i) / static_cast<float>(slices);
            for (const float x : {std::sin(down) * std::cos(round),
                                  std::sin(down) * std::sin(round), std::cos(down)})
            {
                shape.places.push_back(x);
                shape.normals.push_back(x);
            }
        }
    }
    const int row = slices + 1;
    for (int j = 0; j < rings; ++j)
    {
        for (int i = 0; i < slices; ++i)
        {
            const int a = j * row + i;
            for (const int k : {a, a + row, a + row + 1, a, a + row + 1, a + 1})
            {
                shape.indices.push_back(static_cast<unsigned short>(k));
            }
        }
    }
    return shape;
}

// A cube of half size 1 whose edges are rounded a little, so they catch the light.
// It stays inside the true cube.
Shape block_shape()
{
    constexpr int cells = 10;
    constexpr int rounded_cells = 3;
    constexpr float rounding = 0.05F;
    const auto along = [](int i) {
        const float step = rounding / static_cast<float>(rounded_cells);
        if (i <= rounded_cells)
        {
            return -1.0F + step * static_cast<float>(i);
        }
        if (i >= cells - rounded_cells)
        {
            return 1.0F - step * static_cast<float>(cells - i);
        }
        return -1.0F + rounding +
               (2.0F - 2.0F * rounding) * static_cast<float>(i - rounded_cells) /
                   static_cast<float>(cells - 2 * rounded_cells);
    };
    Shape shape;
    for (std::size_t face = 0; face < 6; ++face)
    {
        const std::size_t out = face / 2;
        const float side = face % 2 == 0 ? 1.0F : -1.0F;
        const int first = static_cast<int>(shape.places.size() / 3);
        for (int j = 0; j <= cells; ++j)
        {
            for (int i = 0; i <= cells; ++i)
            {
                std::array<float, 3> p{};
                p[out] = side;
                p[(out + 1) % 3] = along(i);
                p[(out + 2) % 3] = along(j);
                std::array<float, 3> core{};
                float length = 0.0F;
                for (std::size_t k = 0; k < 3; ++k)
                {
                    core[k] = std::clamp(p[k], -1.0F + rounding, 1.0F - rounding);
                    length += (p[k] - core[k]) * (p[k] - core[k]);
                }
                length = std::sqrt(length);
                for (std::size_t k = 0; k < 3; ++k)
                {
                    const float normal = (p[k] - core[k]) / length;
                    shape.normals.push_back(normal);
                    shape.places.push_back(core[k] + normal * rounding);
                }
            }
        }
        for (int j = 0; j < cells; ++j)
        {
            for (int i = 0; i < cells; ++i)
            {
                const int a = first + j * (cells + 1) + i;
                const int b = a + cells + 1;
                const std::array<int, 6> front{a, a + 1, b + 1, a, b + 1, b};
                for (std::size_t k = 0; k < front.size(); ++k)
                {
                    shape.indices.push_back(static_cast<unsigned short>(
                        side > 0.0F ? front[k] : front[front.size() - 1 - k]));
                }
            }
        }
    }
    return shape;
}

// A bar of radius 1 from -1 to 1 along z, or a cone with its point at 1, or only the side of
// the bar.
Shape bar_shape(float end, bool closed)
{
    constexpr int slices = 40;
    Shape shape;
    const auto corner = [&shape](float x, float y, float z, const Vector3& n) {
        shape.places.insert(shape.places.end(), {x, y, z});
        shape.normals.insert(shape.normals.end(), {n.x, n.y, n.z});
    };
    const auto face = [&shape](std::initializer_list<int> corners) {
        for (const int k : corners)
        {
            shape.indices.push_back(static_cast<unsigned short>(k));
        }
    };
    const auto round = [](int i) {
        const float a = 2.0F * PI * static_cast<float>(i) / static_cast<float>(slices);
        return Vector2{std::cos(a), std::sin(a)};
    };
    for (int i = 0; i <= slices; ++i)
    {
        const Vector2 c = round(i);
        const Vector3 out = Vector3Normalize(Vector3{c.x, c.y, (1.0F - end) * 0.5F});
        corner(c.x, c.y, -1.0F, out);
        corner(c.x * end, c.y * end, 1.0F, out);
        if (i < slices)
        {
            const int a = 2 * i;
            face({a, a + 2, a + 3, a, a + 3, a + 1});
        }
    }
    for (const float side : {-1.0F, 1.0F})
    {
        if (!closed || (side > 0.0F && end <= 0.0F))
        {
            continue;
        }
        const int first = static_cast<int>(shape.places.size() / 3);
        for (int i = 0; i < slices; ++i)
        {
            const Vector2 c = round(i);
            corner(c.x, c.y, side, Vector3{0.0F, 0.0F, side});
            if (i >= 2)
            {
                face({first, first + (side > 0.0F ? i - 1 : i), first + (side > 0.0F ? i : i - 1)});
            }
        }
    }
    return shape;
}

// A square of half size 1 in x and z, facing y.
Shape card_shape()
{
    Shape shape;
    shape.places = {-1, 0, -1, -1, 0, 1, 1, 0, 1, 1, 0, -1};
    shape.normals = {0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0};
    shape.indices = {0, 1, 2, 0, 2, 3};
    return shape;
}

Mesh stars_mesh()
{
    Sequence random;
    const Vector3 plane = Vector3Normalize(Vector3{0.32F, 0.66F, 0.64F});
    std::vector<float> places;
    std::vector<float> corners;
    std::vector<unsigned char> colors;
    const auto byte = [](float v) {
        return static_cast<unsigned char>(std::clamp(v, 0.0F, 1.0F) * 255.0F);
    };
    for (int i = 0; i < star_count; ++i)
    {
        const float z = random.next() * 2.0F - 1.0F;
        const float round = random.next() * 2.0F * PI;
        const float across = std::sqrt(1.0F - z * z);
        const float keep = random.next();
        const float bright = std::pow(random.next(), 26.0F);
        const float warm = random.next();
        const float dim = 0.30F + 0.70F * std::pow(random.next(), 3.0F);
        const Vector3 d{across * std::cos(round), across * std::sin(round), z};
        const float from_plane = Vector3DotProduct(d, plane);
        // Half of them lie close to the plane of the far stars.
        if (i >= star_count / 2 && keep > std::exp(-from_plane * from_plane * 9.0F))
        {
            continue;
        }
        const Vector3 c = Vector3Scale(
            Vector3Lerp(Vector3{1.0F, 0.76F, 0.55F}, Vector3{0.62F, 0.78F, 1.0F}, warm), dim);
        for (const Vector2& corner : {Vector2{-1, -1}, Vector2{1, -1}, Vector2{1, 1},
                                      Vector2{-1, -1}, Vector2{1, 1}, Vector2{-1, 1}})
        {
            places.insert(places.end(), {d.x, d.y, d.z});
            corners.insert(corners.end(), {corner.x, corner.y});
            colors.insert(colors.end(), {byte(c.x), byte(c.y), byte(c.z), byte(bright)});
        }
    }
    Mesh mesh{};
    mesh.vertexCount = static_cast<int>(places.size() / 3);
    mesh.triangleCount = mesh.vertexCount / 3;
    mesh.vertices = copied(places);
    mesh.texcoords = copied(corners);
    mesh.colors = static_cast<unsigned char*>(MemAlloc(static_cast<unsigned int>(colors.size())));
    std::memcpy(mesh.colors, colors.data(), colors.size());
    UploadMesh(&mesh, false);
    return mesh;
}

unsigned int cube_map(int size)
{
    const unsigned int id =
        rlLoadTextureCubemap(nullptr, size, RL_PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, 1);
    rlCubemapParameters(id, RL_TEXTURE_MIN_FILTER, RL_TEXTURE_FILTER_LINEAR);
    rlCubemapParameters(id, RL_TEXTURE_MAG_FILTER, RL_TEXTURE_FILTER_LINEAR);
    return id;
}

// How a world is tilted and how far it has turned at the start: a fixed choice,
// since a point has neither.
Quaternion world_turn(Surface surface)
{
    const Vector3 up{0.0F, 0.0F, 1.0F};
    const Vector3 pole = surface == Surface::Giant ? Vector3{0.38F, -0.22F, 1.0F}
                                                   : Vector3{0.12F, 0.10F, 1.0F};
    return QuaternionMultiply(QuaternionFromVector3ToVector3(up, Vector3Normalize(pole)),
                              QuaternionFromAxisAngle(up, -0.8F));
}

} // namespace

struct WorldLook::State
{
    // --- programs, in the order they are loaded ---
    Shading space;
    Shading room;
    Shading stars;
    Shading solid;
    Shading clear;
    Shading faint_floor;
    Shading depth;
    Shading world;
    Shading air;
    Shading ring;
    Shading corona;
    Shading ribbon;
    Shading contact;
    Shading halve;
    Shading tone;
    Shading edge;
    Shading world_map; // used while the maps are made
    RoadLook road;
    bool road_tried{false}; // it is made when a scene has one
    bool road_works{false};

    unsigned int whole{0}; // the vertex array of a triangle over the whole picture
    unsigned int whole_places{0};
    Mesh ball{};
    Mesh small_ball{};
    Mesh block{};
    Mesh bar{};
    Mesh cone{};
    Mesh pane{}; // the side of a bar
    Mesh card{};
    Mesh star_mesh{};
    std::vector<Mesh*> meshes{&ball, &small_ball, &block, &bar,      &cone,
                              &pane, &card,       &star_mesh};
    Material material{};
    bool has_material{false};

    unsigned int sky{0};
    Target ring_map;
    std::array<Maps, surface_count> fine{};
    std::array<Maps, surface_count> rough{};

    Target shadow;
    Target light; // the picture before its tones, which can be brighter than white
    Target shade;
    Target toned;
    std::array<Target, glow_levels> glow{};
    std::array<Target, glow_levels> glow_again{};

    Shape many; // the vertices of one ball, for drawing many in one call

    ~State() { unload(); }

    void unload()
    {
        for (Shading* p : {&space, &room, &stars, &solid, &clear, &faint_floor, &depth, &world, &air,
                           &ring, &corona, &ribbon, &contact, &halve, &tone, &edge, &world_map})
        {
            p->unload();
        }
        road.unload();
        for (Mesh* m : meshes)
        {
            if (m->vertexCount > 0)
            {
                UnloadMesh(*m);
                *m = Mesh{};
            }
        }
        if (has_material)
        {
            // Its shader and pictures belong to others, so only its list is freed.
            MemFree(material.maps);
            has_material = false;
        }
        for (std::array<Maps, surface_count>* set : {&fine, &rough})
        {
            for (Maps& m : *set)
            {
                for (const unsigned int id : {m.color, m.slope})
                {
                    if (id != 0)
                    {
                        rlUnloadTexture(id);
                    }
                }
                m = Maps{};
            }
        }
        if (sky != 0)
        {
            rlUnloadTexture(sky);
            sky = 0;
        }
        if (whole != 0)
        {
            rlUnloadVertexArray(whole);
            rlUnloadVertexBuffer(whole_places);
            whole = 0;
        }
        ring_map.unload();
        shadow.unload();
        unload_sized();
    }

    void unload_sized()
    {
        light.unload();
        shade.unload();
        toned.unload();
        for (std::size_t i = 0; i < glow_levels; ++i)
        {
            glow[i].unload();
            glow_again[i].unload();
        }
    }

    bool load_programs()
    {
        using namespace shaders;
        const std::string v{version};
        const std::string whole_stage = v + whole_vertex;
        const std::string mesh_stage = v + mesh_vertex;
        return space.load(whole_stage, v + space_fragment) &&
               room.load(whole_stage, v + noise + shaders::room + room_fragment) &&
               stars.load(v + stars_vertex, v + stars_fragment) &&
               solid.load(mesh_stage, v + noise + shaders::room + solid_fragment) &&
               clear.load(mesh_stage, v + noise + shaders::room + clear_fragment) &&
               faint_floor.load(mesh_stage, v + faint_floor_fragment) &&
               depth.load(v + depth_vertex, v + depth_fragment) &&
               world.load(mesh_stage, v + world_fragment) &&
               air.load(mesh_stage, v + air_fragment) &&
               ring.load(mesh_stage, v + ring_fragment) &&
               corona.load(mesh_stage, v + corona_fragment) &&
               ribbon.load({}, v + ribbon_fragment) &&
               contact.load(whole_stage, v + noise + contact_fragment) &&
               halve.load(whole_stage, v + halve_fragment) &&
               tone.load(whole_stage, v + noise + tone_fragment) &&
               edge.load(whole_stage, v + edge_fragment) &&
               world_map.load(whole_stage, v + noise + cube_face + world_map_fragment);
    }

    // --- drawing over the whole of a target ---
    void fill(Shading& program)
    {
        rlEnableShader(program.id());
        rlEnableVertexArray(whole);
        rlDrawVertexArray(0, 3);
        rlDisableVertexArray();
        rlDisableShader();
    }

    // Draws the six faces of one cube map, or of two that are made together.
    // False when the driver cannot draw into them.
    template <typename Set>
    bool make_cube(Shading& program, unsigned int first, unsigned int second, int size, Set set)
    {
        rlDisableDepthTest();
        rlDisableBackfaceCulling();
        rlDisableColorBlend();
        const unsigned int frame = rlLoadFramebuffer();
        bool complete = frame != 0;
        for (int f = 0; f < 6 && complete; ++f)
        {
            rlFramebufferAttach(frame, first, RL_ATTACHMENT_COLOR_CHANNEL0,
                                RL_ATTACHMENT_CUBEMAP_POSITIVE_X + f, 0);
            if (second != 0)
            {
                rlFramebufferAttach(frame, second, RL_ATTACHMENT_COLOR_CHANNEL1,
                                    RL_ATTACHMENT_CUBEMAP_POSITIVE_X + f, 0);
            }
            complete = rlFramebufferComplete(frame);
            rlEnableFramebuffer(frame);
            rlActiveDrawBuffers(second != 0 ? 2 : 1);
            rlViewport(0, 0, size, size);
            set(program);
            program.set("face", f);
            fill(program);
        }
        rlDisableFramebuffer();
        // The maps are attached to it and outlive it, so they are taken off first;
        // raylib deletes what it finds as a depth attachment, and there is none.
        if (frame != 0)
        {
            rlUnloadFramebuffer(frame);
        }
        return complete;
    }

    bool make_maps(Maps& maps, Surface surface, int size)
    {
        maps.color = cube_map(size);
        maps.slope = cube_map(size);
        return make_cube(world_map, maps.color, maps.slope, size, [&](Shading& p) {
            p.set("kind", static_cast<int>(surface));
            p.set("size", static_cast<float>(size));
        });
    }

    bool start()
    {
        if (!load_programs())
        {
            return false;
        }
        const float corners[9]{-1, -1, 0, 3, -1, 0, -1, 3, 0};
        whole = rlLoadVertexArray();
        rlEnableVertexArray(whole);
        whole_places = rlLoadVertexBuffer(corners, static_cast<int>(sizeof corners), false);
        rlSetVertexAttribute(0, 3, RL_FLOAT, false, 0, 0);
        rlEnableVertexAttribute(0);
        rlDisableVertexArray();

        ball = uploaded(ball_shape(64, 96));
        small_ball = uploaded(ball_shape(12, 18));
        block = uploaded(block_shape());
        bar = uploaded(bar_shape(1.0F, true));
        cone = uploaded(bar_shape(0.0F, true));
        pane = uploaded(bar_shape(1.0F, false));
        card = uploaded(card_shape());
        star_mesh = stars_mesh();
        many = ball_shape(8, 12);
        material = LoadMaterialDefault();
        has_material = true;

        rlDisableDepthTest();
        rlDisableBackfaceCulling();
        rlDisableColorBlend();
        using namespace shaders;
        const std::string head = std::string{version} + noise;
        Shading sky_program;
        Shading ring_program;
        sky = cube_map(fine_map);
        bool made = sky_program.load(std::string{version} + whole_vertex,
                                     head + cube_face + sky_map_fragment) &&
                    ring_program.load(std::string{version} + whole_vertex,
                                      head + ring_map_fragment) &&
                    make_cube(sky_program, sky, 0, fine_map, [](Shading&) {}) &&
                    ring_map.make(1024, 1, false, false) &&
                    shadow.make(shadow_size, shadow_size, false, true);
        if (made)
        {
            ring_map.use();
            fill(ring_program);
            rlDisableFramebuffer();
        }
        sky_program.unload();
        ring_program.unload();
        give_back_state();
        return made;
    }

    bool resize(int width, int height)
    {
        if (light.width == width && light.height == height && light.frame != 0)
        {
            return true;
        }
        bool made = light.make(width, height, true, true) &&
                    shade.make(width / 2, height / 2, false, false) &&
                    toned.make(width, height, false, false);
        int w = width / 2;
        int h = height / 2;
        for (std::size_t i = 0; i < glow_levels && made; ++i)
        {
            made = glow[i].make(w, h, true, false) && glow_again[i].make(w, h, true, false);
            w = std::max(w / 2, 2);
            h = std::max(h / 2, 2);
        }
        if (!made)
        {
            unload_sized();
        }
        return made;
    }

    // As raylib and the interface expect to find it.
    void give_back_state() const
    {
        for (int slot = 7; slot >= 0; --slot)
        {
            rlActiveTextureSlot(slot);
            rlDisableTexture();
            rlDisableTextureCubemap();
        }
        rlDisableFramebuffer();
        rlSetBlendMode(RL_BLEND_ALPHA);
        rlEnableColorBlend();
        rlDisableDepthTest();
        rlEnableDepthMask();
        rlEnableBackfaceCulling();
        rlSetCullFace(RL_CULL_FACE_BACK);
        rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());
    }

    static View view_of(const CameraSetup& camera, float aspect)
    {
        View v;
        v.eye = Vector3{camera.position[0], camera.position[1], camera.position[2]};
        v.near_plane = static_cast<float>(camera.near_plane);
        v.far_plane = static_cast<float>(camera.far_plane);
        v.tangent_y = static_cast<float>(std::tan(camera.fovy_degrees * 0.5 * DEG2RAD));
        v.tangent_x = v.tangent_y * aspect;
        v.view = MatrixLookAt(v.eye, Vector3{},
                              Vector3{camera.up[0], camera.up[1], camera.up[2]});
        const double top = camera.near_plane * static_cast<double>(v.tangent_y);
        const double right = camera.near_plane * static_cast<double>(v.tangent_x);
        v.lift = static_cast<float>(camera.lift);
        v.projection = MatrixFrustum(-right, right, -top * (1.0 + camera.lift),
                                     top * (1.0 - camera.lift), camera.near_plane,
                                     camera.far_plane);
        v.both = MatrixMultiply(v.view, v.projection);
        return v;
    }

    static Matrix ball_place(const Ball& b)
    {
        return placed(Vector3{b.radius, b.radius, b.radius}, turn_of(b.turn), vec(b.at));
    }
    static Matrix block_place(const Block& b)
    {
        return placed(vec(b.half), turn_of(b.turn), vec(b.at));
    }
    static Matrix bar_place(const Bar& b)
    {
        return placed(Vector3{b.radius, b.radius, b.half}, turn_of(b.turn), vec(b.at));
    }
    static bool is_clear(const Bar& b)
    {
        return b.stuff == Bar::Stuff::Water || b.stuff == Bar::Stuff::Glass;
    }
    const Mesh& ball_mesh(const Ball& b, const View& v) const
    {
        const float apart = std::max(Vector3Distance(v.eye, vec(b.at)), 1e-6F);
        return b.radius / apart > 0.02F ? ball : small_ball;
    }

    // Many balls in one call, each with the color of its vertices.
    // Drawn with a map of its own. Of very many balls only the star is.
    static bool is_world(const Ball& b, bool all_at_once)
    {
        return b.surface == Surface::Star ||
               (!all_at_once && b.surface != Surface::Plain && b.surface != Surface::Striped);
    }

    void draw_many(const std::vector<Ball>& balls)
    {
        rlSetTexture(rlGetTextureIdDefault());
        rlBegin(RL_TRIANGLES); // the batch draws itself whenever it is full
        for (const Ball& b : balls)
        {
            if (b.surface == Surface::Star)
            {
                continue; // it gives the light, and is drawn by itself
            }
            rlColor4ub(b.color.r, b.color.g, b.color.b, 255);
            for (const unsigned short k : many.indices)
            {
                const float* n = &many.places[std::size_t{3} * k];
                rlNormal3f(n[0], n[1], n[2]);
                rlVertex3f(b.at.x + n[0] * b.radius, b.at.y + n[1] * b.radius,
                           b.at.z + n[2] * b.radius);
            }
        }
        rlEnd();
        rlDrawRenderBatchActive();
    }

    // Returns what takes a place to a place in the shadow map.
    Matrix draw_shadows(const WorldPicture& picture, const View& v, bool all_at_once)
    {
        // Close to, only what is near the target is in the map, so its edges stay
        // sharp; from far away all of the scene is.
        const float far_away = Vector3Length(v.eye);
        const float reach = std::clamp(far_away * 0.9F, 0.02F, 1.7F);
        const Vector3 middle =
            Vector3Scale(vec(picture.middle), std::clamp(reach / 1.7F, 0.0F, 1.0F));
        const Vector3 light_at = vec(picture.to_light);
        const Matrix view = MatrixLookAt(Vector3Add(middle, Vector3Scale(light_at, 4.0F)), middle,
                                         std::fabs(light_at.z) > 0.999F
                                             ? Vector3{0.0F, 1.0F, 0.0F}
                                             : Vector3{0.0F, 0.0F, 1.0F});
        const Matrix projection = MatrixOrtho(-reach, reach, -reach, reach, 0.1, 8.0);
        shadow.use();
        rlEnableDepthTest();
        rlEnableDepthMask();
        rlEnableBackfaceCulling();
        rlClearScreenBuffers();
        rlSetMatrixModelview(view);
        rlSetMatrixProjection(projection);
        if (all_at_once)
        {
            BeginShaderMode(depth.shader());
            draw_many(picture.balls);
            EndShaderMode();
        }
        else
        {
            for (const Ball& b : picture.balls)
            {
                draw_mesh(material, depth, ball_mesh(b, v), ball_place(b));
            }
        }
        for (const Block& b : picture.blocks)
        {
            draw_mesh(material, depth, block, block_place(b));
        }
        for (const Bar& b : picture.bars)
        {
            if (!is_clear(b))
            {
                draw_mesh(material, depth, b.stuff == Bar::Stuff::Cone ? cone : bar, bar_place(b));
            }
        }
        return MatrixMultiply(view, projection);
    }

    void draw_sky(const WorldPicture& picture, const View& v)
    {
        rlDisableDepthTest();
        rlDisableBackfaceCulling();
        rlDisableColorBlend();
        const bool in_space = picture.place == Place::Space;
        Shading& program = in_space ? space : room;
        program.set("from_screen", MatrixInvert(v.both));
        program.set("eye", v.eye);
        rlEnableShader(program.id());
        if (in_space)
        {
            program.picture("sky_map", sky, 0, true);
        }
        fill(program);
        rlActiveTextureSlot(0);
        rlDisableTextureCubemap();
        if (!in_space)
        {
            return;
        }
        rlEnableColorBlend();
        rlSetBlendMode(RL_BLEND_CUSTOM_SEPARATE);
        stars.set("view_projection", v.both);
        stars.set("eye", v.eye);
        stars.set("pixel", Vector2{1.0F / (static_cast<float>(light.width) * 720.0F /
                                           static_cast<float>(light.height)),
                                   1.0F / 720.0F});
        draw_mesh(material, stars, star_mesh, MatrixIdentity());
        rlDisableColorBlend();
    }

    // What every surface with a light and a shadow on it needs to know.
    void prepare_solid(const WorldPicture& picture, const View& v, const Matrix& light_matrix)
    {
        const bool in_space = picture.place == Place::Space;
        solid.set("eye", v.eye);
        solid.set("to_light", vec(picture.to_light));
        Vector4 lamp{};
        if (picture.star)
        {
            lamp = Vector4{picture.star->x, picture.star->y, picture.star->z, 1.0F};
        }
        solid.set("lamp", lamp);
        solid.set("light_matrix", light_matrix);
        solid.set("texel", 1.0F / static_cast<float>(shadow_size));
        solid.set("dim", in_space ? 0.06F : 1.0F);
        std::vector<Vector4> floors;
        for (const Floor& f : picture.floors)
        {
            floors.push_back(Vector4{f.normal.x, f.normal.y, f.normal.z, f.offset});
        }
        solid.set("floors", floors);
        solid.set("floor_count", static_cast<int>(floors.size()));
        solid.set("own_floor", -1);
        solid.set("middle", vec(picture.middle));
    }

    void draw_worlds(const WorldPicture& picture, const View& v, bool all_at_once)
    {
        const Vector3 star = picture.star ? vec(*picture.star)
                                          : Vector3Scale(vec(picture.to_light), 1e4F);
        std::vector<Vector4> large;
        for (const Ball& b : picture.balls)
        {
            if (b.surface != Surface::Star && large.size() < 17)
            {
                large.push_back(Vector4{b.at.x, b.at.y, b.at.z, b.radius});
            }
        }
        world.set("eye", v.eye);
        world.set("star", star);
        bool made_one = false; // maps, at most one set to a picture so the run goes on
        for (const Ball& b : picture.balls)
        {
            if (!is_world(b, all_at_once))
            {
                continue;
            }
            const std::size_t kind = static_cast<std::size_t>(b.surface);
            const float apart = std::max(Vector3Distance(v.eye, vec(b.at)), 1e-6F);
            const bool near = b.radius / apart > 0.02F;
            if (rough[kind].color == 0)
            {
                with_state_kept([&] { make_maps(rough[kind], b.surface, rough_map); });
            }
            if (near && fine[kind].color == 0 && !made_one)
            {
                made_one = true;
                with_state_kept([&] { make_maps(fine[kind], b.surface, fine_map); });
            }
            const Maps& maps = near && fine[kind].color != 0 ? fine[kind] : rough[kind];
            world.set("center", vec(b.at));
            world.set("radius", b.radius);
            world.set("kind", static_cast<int>(b.surface));
            std::vector<Vector4> others;
            for (const Vector4& o : large)
            {
                if (Vector3Distance(Vector3{o.x, o.y, o.z}, vec(b.at)) > 1e-5F &&
                    others.size() < 16)
                {
                    others.push_back(o);
                }
            }
            world.set("others", others);
            world.set("other_count", static_cast<int>(others.size()));
            const Quaternion turn = world_turn(b.surface);
            const Vector3 pole = Vector3RotateByQuaternion(Vector3{0.0F, 0.0F, 1.0F}, turn);
            world.set("ring", Vector4{pole.x, pole.y, pole.z, b.ring ? 1.0F : 0.0F});
            draw_mesh(material, world, near ? ball : small_ball,
                      placed(Vector3{b.radius, b.radius, b.radius}, turn, vec(b.at)), maps,
                      "ring_map", ring_map.color);
        }
        for (Shading* p : {&air, &ring})
        {
            p->set("eye", v.eye);
            p->set("star", star);
        }
    }

    // Makes something while a picture is being drawn, and goes back to it.
    template <typename Make>
    void with_state_kept(Make make)
    {
        make();
        light.use();
        rlEnableDepthTest();
        rlEnableDepthMask();
        rlEnableBackfaceCulling();
    }

    void draw_solids(const WorldPicture& picture, const View& v, bool all_at_once)
    {
        rlEnableDepthTest();
        rlEnableDepthMask();
        rlEnableBackfaceCulling();
        if (all_at_once)
        {
            solid.set("surface", 4);
            solid.set("matModel", MatrixIdentity()); // the batch has none
            BeginShaderMode(solid.shader());
            SetShaderValueTexture(solid.shader(), GetShaderLocation(solid.shader(), "shadow_map"),
                                  Texture2D{shadow.depth, shadow_size, shadow_size, 1,
                                            PIXELFORMAT_UNCOMPRESSED_R32});
            draw_many(picture.balls);
            EndShaderMode();
            draw_worlds(picture, v, all_at_once);
        }
        else
        {
            draw_worlds(picture, v, all_at_once);
            for (const Ball& b : picture.balls)
            {
                if (b.surface == Surface::Plain || b.surface == Surface::Striped)
                {
                    solid.set("surface", b.surface == Surface::Striped ? 1 : 0);
                    solid.set("tint", color_of(b.color));
                    draw_mesh(material, solid, ball_mesh(b, v), ball_place(b), {}, "shadow_map",
                              shadow.depth);
                }
            }
        }
        for (const Block& b : picture.blocks)
        {
            solid.set("surface", b.wood ? 2 : 0);
            solid.set("tint", color_of(b.color));
            draw_mesh(material, solid, block, block_place(b), {}, "shadow_map", shadow.depth);
        }
        solid.set("surface", 0);
        for (const Bar& b : picture.bars)
        {
            if (!is_clear(b))
            {
                solid.set("tint", color_of(b.color));
                draw_mesh(material, solid, b.stuff == Bar::Stuff::Cone ? cone : bar, bar_place(b),
                          {}, "shadow_map", shadow.depth);
            }
        }
    }

    // A floor is a card, far larger than the scene, that faces the side things are
    // on. From the other side it is not drawn, so that it hides nothing.
    void draw_floors(const WorldPicture& picture, const View& v, bool solid_ones)
    {
        for (std::size_t i = 0; i < picture.floors.size(); ++i)
        {
            const Floor& f = picture.floors[i];
            if (f.solid != solid_ones)
            {
                continue;
            }
            Shading& program = f.solid ? solid : faint_floor;
            const Vector3 normal = vec(f.normal);
            const Vector3 foot = Vector3Scale(normal, f.offset);
            program.set("eye", v.eye);
            program.set("floor_u", vec(f.u));
            program.set("floor_v", vec(f.v));
            program.set("middle", vec(picture.middle));
            program.set("foot", foot);
            program.set("floor_grid", Vector4{f.u_offset, f.v_offset, picture.grid, f.reach});
            if (f.solid)
            {
                program.set("surface", 3);
                program.set("own_floor", static_cast<int>(i));
            }
            if (!f.solid)
            {
                rlDisableBackfaceCulling(); // lines hide nothing from below either
            }
            const float size = v.far_plane;
            const Matrix at =
                placed(Vector3{size, 1.0F, size},
                       QuaternionFromVector3ToVector3(Vector3{0.0F, 1.0F, 0.0F}, normal), foot);
            draw_mesh(material, program, card, at, {}, f.solid ? "shadow_map" : nullptr, shadow.depth);
            rlEnableBackfaceCulling();
        }
    }

    void draw_ribbons(const WorldPicture& picture, const View& v, float height)
    {
        if (picture.ribbons.empty())
        {
            return;
        }
        rlDrawRenderBatchActive();
        rlSetMatrixModelview(v.view);
        rlSetMatrixProjection(v.projection);
        rlDisableBackfaceCulling();
        BeginShaderMode(ribbon.shader());
        rlSetBlendMode(RL_BLEND_CUSTOM_SEPARATE);
        rlSetTexture(rlGetTextureIdDefault());
        rlBegin(RL_TRIANGLES);
        for (const Ribbon& r : picture.ribbons)
        {
            // Half the width at distance 1; the soft edge takes a third of it.
            const float wide = r.pixels * 1.35F * v.tangent_y / height;
            const auto side = [&](std::size_t i) {
                const Vector3 before = vec(r.parts[i == 0 ? 0 : i - 1].at);
                const Vector3 after = vec(r.parts[std::min(i + 1, r.parts.size() - 1)].at);
                const Vector3 to_eye = Vector3Subtract(v.eye, vec(r.parts[i].at));
                const Vector3 across =
                    Vector3CrossProduct(Vector3Subtract(after, before), to_eye);
                return Vector3Scale(Vector3Normalize(across), Vector3Length(to_eye) * wide);
            };
            const auto corner = [&](std::size_t i, const Vector3& out, float sign) {
                const Vector3 at =
                    Vector3Add(vec(r.parts[i].at), Vector3Scale(out, sign));
                const Vector3 c = color_of(r.color);
                rlColor4f(c.x, c.y, c.z, std::clamp(r.parts[i].strength, 0.0F, 1.0F));
                rlTexCoord2f(0.0F, sign > 0.0F ? 0.0F : 1.0F);
                rlVertex3f(at.x, at.y, at.z);
            };
            for (std::size_t i = 0; i + 1 < r.parts.size(); ++i)
            {
                const Vector3 a = side(i);
                const Vector3 b = side(i + 1);
                corner(i, a, 1.0F);
                corner(i, a, -1.0F);
                corner(i + 1, b, -1.0F);
                corner(i, a, 1.0F);
                corner(i + 1, b, -1.0F);
                corner(i + 1, b, 1.0F);
            }
        }
        rlEnd();
        rlDrawRenderBatchActive();
        EndShaderMode();
    }

    // Water and glass, which a picture has in the order that they are drawn in.
    void draw_clear(const WorldPicture& picture, const View& v)
    {
        clear.set("eye", v.eye);
        clear.set("to_light", vec(picture.to_light));
        for (const Bar& b : picture.bars)
        {
            if (!is_clear(b))
            {
                continue;
            }
            const bool water = b.stuff == Bar::Stuff::Water;
            clear.set("tint", color_of(b.color));
            clear.set("hides", water ? 0.62F : 0.07F);
            if (!water) // the far side is seen through the near one
            {
                rlSetCullFace(RL_CULL_FACE_FRONT);
                draw_mesh(material, clear, pane, bar_place(b));
                rlSetCullFace(RL_CULL_FACE_BACK);
            }
            draw_mesh(material, clear, water ? bar : pane, bar_place(b));
        }
    }

    // Rings, air and the glow of a star, the farthest first.
    void draw_see_through(const WorldPicture& picture, const View& v, bool all_at_once)
    {
        std::vector<const Ball*> balls;
        for (const Ball& b : picture.balls)
        {
            if (is_world(b, all_at_once) && b.surface != Surface::Rock)
            {
                balls.push_back(&b);
            }
        }
        std::sort(balls.begin(), balls.end(), [&](const Ball* a, const Ball* b) {
            return Vector3DistanceSqr(v.eye, vec(a->at)) > Vector3DistanceSqr(v.eye, vec(b->at));
        });
        for (const Ball* b : balls)
        {
            const Vector3 at = vec(b->at);
            if (b->surface == Surface::Star)
            {
                constexpr float size = 9.0F;
                rlDisableBackfaceCulling();
                corona.set("size", size);
                const Vector3 to_eye = Vector3Normalize(Vector3Subtract(v.eye, at));
                draw_mesh(material, corona, card,
                          placed(Vector3{size * b->radius, 1.0F, size * b->radius},
                                 QuaternionFromVector3ToVector3(Vector3{0.0F, 1.0F, 0.0F}, to_eye),
                                 at));
                continue;
            }
            if (b->ring)
            {
                rlDisableBackfaceCulling();
                ring.set("center", at);
                ring.set("radius", b->radius);
                const Vector3 pole = Vector3RotateByQuaternion(Vector3{0.0F, 0.0F, 1.0F},
                                                               world_turn(b->surface));
                const float size = 2.4F * b->radius;
                draw_mesh(material, ring, card,
                          placed(Vector3{size, 1.0F, size},
                                 QuaternionFromVector3ToVector3(Vector3{0.0F, 1.0F, 0.0F}, pole),
                                 at),
                          {}, "ring_map", ring_map.color);
            }
            air.set("center", at);
            air.set("radius", b->radius);
            air.set("thick", b->surface == Surface::Ocean ? 1.0F : 0.0F);
            air.set("tint", b->surface == Surface::Giant    ? Vector3{0.90F, 0.75F, 0.50F}
                            : b->surface == Surface::Desert ? Vector3{1.00F, 0.55F, 0.35F}
                            : b->surface == Surface::Ice    ? Vector3{0.45F, 0.75F, 1.00F}
                                                            : Vector3{1.00F, 0.85F, 0.50F});
            rlEnableBackfaceCulling();
            for (const bool inside : {false, true})
            {
                air.set("inside", inside ? 1.0F : 0.0F);
                const float r = b->radius * (inside ? 1.0015F : 1.0565F);
                // Beyond the edge the far side of the shell is drawn, which the
                // ball does not hide and the eye can be inside of.
                rlSetCullFace(inside ? RL_CULL_FACE_BACK : RL_CULL_FACE_FRONT);
                draw_mesh(material, air, ball, placed(Vector3{r, r, r}, QuaternionIdentity(), at));
            }
            rlSetCullFace(RL_CULL_FACE_BACK);
        }
    }

    // Contact shade, the light that runs over, the tones and the edges.
    void finish(const WorldPicture& picture, const View& v, const Viewport& viewport)
    {
        rlDisableColorBlend();
        rlDisableDepthTest();
        rlDisableDepthMask();
        rlDisableBackfaceCulling();
        const bool in_space = picture.place == Place::Space;
        const bool by_day = picture.place == Place::Road;

        shade.use();
        if (in_space)
        {
            rlClearColor(255, 255, 255, 255);
            rlClearScreenBuffers();
        }
        else
        {
            contact.set("near_far", Vector2{v.near_plane, v.far_plane});
            contact.set("half_angle", Vector2{v.tangent_x, v.tangent_y});
            contact.set("lift", v.lift);
            contact.set("reach", 0.12F);
            rlEnableShader(contact.id());
            contact.picture("depth_map", light.depth, 0);
            fill(contact);
        }

        const Target* from = &light;
        for (std::size_t i = 0; i < glow_levels; ++i)
        {
            for (Target* to : {&glow[i], &glow_again[i]})
            {
                to->use();
                halve.set("pixel", Vector2{1.0F / static_cast<float>(from->width),
                                           1.0F / static_cast<float>(from->height)});
                halve.set("cut", from == &light ? (in_space ? 0.9F : by_day ? 1.25F : 1.6F) : 0.0F);
                rlEnableShader(halve.id());
                halve.picture("source", from->color, 0);
                fill(halve);
                from = to;
            }
        }

        toned.use();
        tone.set("contact_part", in_space ? 0.0F : by_day ? 0.6F : 0.75F);
        tone.set("exposure", in_space ? 1.0F : by_day ? 0.80F : 0.85F);
        tone.set("contact_pixel", Vector2{1.0F / static_cast<float>(shade.width),
                                          1.0F / static_cast<float>(shade.height)});
        rlEnableShader(tone.id());
        tone.picture("source", light.color, 0);
        constexpr std::array<const char*, glow_levels> names{"glow0", "glow1", "glow2", "glow3",
                                                             "glow4"};
        for (std::size_t i = 0; i < glow_levels; ++i)
        {
            tone.picture(names[i], glow_again[i].color, static_cast<int>(i) + 1);
        }
        tone.picture("contact", shade.color, 6);
        fill(tone);

        rlDisableFramebuffer();
        rlViewport(viewport.x, GetRenderHeight() - viewport.y - viewport.height, viewport.width,
                   viewport.height);
        edge.set("pixel", Vector2{1.0F / static_cast<float>(toned.width),
                                  1.0F / static_cast<float>(toned.height)});
        rlEnableShader(edge.id());
        edge.picture("source", toned.color, 0);
        fill(edge);
    }

    bool can_draw(Place place)
    {
        if (place != Place::Road)
        {
            return true;
        }
        if (!road_tried)
        {
            road_tried = true;
            road_works = road.start();
            if (!road_works)
            {
                road.unload();
                std::cerr << "malloy_viewer: this computer cannot draw a road in the full look, "
                             "so the simple picture is used for it\n";
            }
        }
        return road_works;
    }

    bool draw(const WorldPicture& picture, const Viewport& viewport, float resolution)
    {
        if (viewport.width < 2 || viewport.height < 2)
        {
            return true; // nothing of the world is in sight
        }
        rlDrawRenderBatchActive();
        const int width =
            std::max(static_cast<int>(static_cast<float>(viewport.width) * resolution), 2);
        const int height =
            std::max(static_cast<int>(static_cast<float>(viewport.height) * resolution), 2);
        if (!resize(width, height))
        {
            give_back_state();
            return false;
        }
        const Matrix old_view = rlGetMatrixModelview();
        const Matrix old_projection = rlGetMatrixProjection();

        CameraSetup camera = picture.camera;
        if (!picture.floors.empty())
        {
            camera.far_plane = std::max(camera.far_plane, 60.0); // to the horizon
        }
        camera.far_plane = std::max(camera.far_plane, 12.0);
        camera.near_plane = std::max(camera.near_plane, camera.far_plane / 50000.0);
        const View v = view_of(camera, static_cast<float>(viewport.width) /
                                           static_cast<float>(viewport.height));
        const bool all_at_once = picture.balls.size() > many_balls;
        // The light that the eye sees is added to what is there, of which one minus
        // alpha shows through.
        rlSetBlendFactorsSeparate(1, one_minus_source_alpha, 1, one_minus_source_alpha, add, add);

        rlDisableColorBlend();
        if (picture.place == Place::Road)
        {
            shadow.use();
            rlEnableDepthTest();
            rlEnableDepthMask();
            rlEnableBackfaceCulling();
            rlClearScreenBuffers();
            const Matrix seen_from_light = road.draw_shadows(picture, v, depth, material);
            light.use();
            rlEnableDepthMask();
            rlClearColor(0, 0, 0, 255);
            rlClearScreenBuffers();
            road.draw(picture, v, seen_from_light, shadow.depth, whole, material);
            finish(picture, v, viewport);
            rlSetMatrixModelview(old_view);
            rlSetMatrixProjection(old_projection);
            give_back_state();
            return true;
        }
        Matrix light_matrix = MatrixIdentity();
        if (picture.place == Place::Workshop)
        {
            light_matrix = draw_shadows(picture, v, all_at_once);
        }

        light.use();
        rlEnableDepthMask();
        rlClearColor(0, 0, 0, 255);
        rlClearScreenBuffers();
        draw_sky(picture, v);
        rlSetMatrixModelview(v.view);
        rlSetMatrixProjection(v.projection);
        prepare_solid(picture, v, light_matrix);
        draw_solids(picture, v, all_at_once);
        rlEnableColorBlend();
        rlSetBlendMode(RL_BLEND_CUSTOM_SEPARATE);
        draw_floors(picture, v, true);
        rlDisableDepthMask();
        draw_floors(picture, v, false);
        draw_ribbons(picture, v, static_cast<float>(viewport.height));
        rlSetBlendMode(RL_BLEND_CUSTOM_SEPARATE);
        rlEnableColorBlend();
        rlEnableDepthTest();
        rlDisableDepthMask();
        rlSetMatrixModelview(v.view);
        rlSetMatrixProjection(v.projection);
        draw_see_through(picture, v, all_at_once);
        rlEnableBackfaceCulling();
        draw_clear(picture, v);
        finish(picture, v, viewport);

        rlSetMatrixModelview(old_view);
        rlSetMatrixProjection(old_projection);
        give_back_state();
        return true;
    }
};

WorldLook::WorldLook() = default;
WorldLook::~WorldLook() = default;

bool WorldLook::start()
{
    state_ = std::make_unique<State>();
    if (!state_->start())
    {
        state_.reset();
    }
    return state_ != nullptr;
}

bool WorldLook::can_draw(Place place)
{
    return state_->can_draw(place);
}

bool WorldLook::draw(const WorldPicture& picture, const Viewport& viewport, float resolution)
{
    return state_ != nullptr && state_->draw(picture, viewport, resolution);
}
} // namespace viewer
