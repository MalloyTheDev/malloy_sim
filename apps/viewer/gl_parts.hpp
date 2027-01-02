#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

// With window.cpp, world_look.cpp and road_look.cpp, the only file that includes raylib.
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>

#include "world_picture.hpp"

// What world_look.cpp and road_look.cpp draw with: programs for the graphics card, meshes,
// and the camera as the card wants it.
namespace viewer
{
inline constexpr int shadow_size = 2048; // pixels along a side of the map of shadows

Vector3 vec(const Float3& f);
Vector3 color_of(const Rgb& c);
Quaternion turn_of(const Float4& q);
Matrix placed(const Vector3& scale, const Quaternion& turn, const Vector3& at);
// In memory that raylib frees together with a mesh.
float* copied(const std::vector<float>& from);
Mesh uploaded(const Shape& shape);

class Shading
{
public:
    // False when the driver refuses it; raylib has then said why on stderr.
    bool load(const std::string& vertex, const std::string& fragment)
    {
        shader_ = LoadShaderFromMemory(vertex.empty() ? nullptr : vertex.c_str(),
                                       fragment.c_str());
        loaded_ = shader_.id != 0 && shader_.id != rlGetShaderIdDefault();
        return loaded_;
    }
    void unload()
    {
        if (loaded_)
        {
            UnloadShader(shader_);
            loaded_ = false;
        }
    }

    Shader& shader() { return shader_; }
    unsigned int id() const { return shader_.id; }

    void set(const char* name, float v) { put(name, &v, SHADER_UNIFORM_FLOAT); }
    void set(const char* name, int v) { put(name, &v, SHADER_UNIFORM_INT); }
    void set(const char* name, const Vector2& v) { put(name, &v, SHADER_UNIFORM_VEC2); }
    void set(const char* name, const Vector3& v) { put(name, &v, SHADER_UNIFORM_VEC3); }
    void set(const char* name, const Vector4& v) { put(name, &v, SHADER_UNIFORM_VEC4); }
    void set(const char* name, const Matrix& v) { SetShaderValueMatrix(shader_, at(name), v); }
    void set(const char* name, const std::vector<Vector4>& v)
    {
        if (!v.empty())
        {
            SetShaderValueV(shader_, at(name), v.data(), SHADER_UNIFORM_VEC4,
                            static_cast<int>(v.size()));
        }
    }
    // Binds a picture to a slot and tells the shader, which has to be in use.
    void picture(const char* name, unsigned int texture, int slot, bool cube = false)
    {
        rlActiveTextureSlot(slot);
        if (cube)
        {
            rlEnableTextureCubemap(texture);
        }
        else
        {
            rlEnableTexture(texture);
        }
        rlSetUniform(at(name), &slot, RL_SHADER_UNIFORM_INT, 1);
    }

private:
    int at(const char* name)
    {
        const auto found = places_.find(name);
        if (found != places_.end())
        {
            return found->second;
        }
        return places_.emplace(name, GetShaderLocation(shader_, name)).first->second;
    }
    void put(const char* name, const void* value, int type)
    {
        SetShaderValue(shader_, at(name), value, type);
    }

    Shader shader_{};
    bool loaded_{false};
    std::map<std::string, int> places_;
};

struct Maps
{
    unsigned int color{0};
    unsigned int slope{0};
};

// What one picture is seen through.
struct View
{
    Vector3 eye{};
    float near_plane{0.01F};
    float far_plane{100.0F};
    float tangent_x{1.0F}; // of half the angle of view
    float tangent_y{1.0F};
    float lift{0.0F}; // CameraSetup::lift
    Matrix view{};
    Matrix projection{};
    Matrix both{};
};

// Draws a mesh with up to three pictures: two cube maps and a flat one. The
// names are those of the shader's samplers.
void draw_mesh(Material& material, Shading& program, const Mesh& mesh, const Matrix& at,
               const Maps& maps = {}, const char* flat_name = nullptr, unsigned int flat = 0);
} // namespace viewer
