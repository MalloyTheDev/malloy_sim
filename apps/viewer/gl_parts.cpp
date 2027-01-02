#include "gl_parts.hpp"

#include <cstddef>
#include <cstring>

namespace viewer
{
Vector3 vec(const Float3& f)
{
    return Vector3{f.x, f.y, f.z};
}

Vector3 color_of(const Rgb& c)
{
    return Vector3{static_cast<float>(c.r) / 255.0F, static_cast<float>(c.g) / 255.0F,
                   static_cast<float>(c.b) / 255.0F};
}

Quaternion turn_of(const Float4& q)
{
    return Quaternion{q.x, q.y, q.z, q.w};
}

Matrix placed(const Vector3& scale, const Quaternion& turn, const Vector3& at)
{
    return MatrixMultiply(MatrixMultiply(MatrixScale(scale.x, scale.y, scale.z),
                                         QuaternionToMatrix(turn)),
                          MatrixTranslate(at.x, at.y, at.z));
}

float* copied(const std::vector<float>& from)
{
    const std::size_t bytes = from.size() * sizeof(float);
    auto* to = static_cast<float*>(MemAlloc(static_cast<unsigned int>(bytes)));
    std::memcpy(to, from.data(), bytes);
    return to;
}

Mesh uploaded(const Shape& shape)
{
    Mesh mesh{};
    mesh.vertexCount = static_cast<int>(shape.places.size() / 3);
    mesh.triangleCount = static_cast<int>(shape.indices.size() / 3);
    mesh.vertices = copied(shape.places);
    mesh.normals = copied(shape.normals);
    if (!shape.marks.empty())
    {
        mesh.texcoords = copied(shape.marks);
    }
    const std::size_t bytes = shape.indices.size() * sizeof(unsigned short);
    mesh.indices = static_cast<unsigned short*>(MemAlloc(static_cast<unsigned int>(bytes)));
    std::memcpy(mesh.indices, shape.indices.data(), bytes);
    UploadMesh(&mesh, false);
    return mesh;
}

// Draws a mesh with up to three pictures: two cube maps and a flat one. The
// names are those of the shader's samplers.
void draw_mesh(Material& material, Shading& program, const Mesh& mesh, const Matrix& at,
               const Maps& maps, const char* flat_name, unsigned int flat)
{
    Shader& shader = program.shader();
    const auto sampler = [&](int which, int map, const char* name, unsigned int id) {
        shader.locs[which] = name != nullptr ? GetShaderLocation(shader, name) : -1;
        material.maps[map].texture.id = name != nullptr ? id : 0;
    };
    const bool cubes = maps.color != 0;
    sampler(SHADER_LOC_MAP_CUBEMAP, MATERIAL_MAP_CUBEMAP, cubes ? "color_map" : nullptr,
            maps.color);
    sampler(SHADER_LOC_MAP_IRRADIANCE, MATERIAL_MAP_IRRADIANCE,
            cubes ? "slope_map" : nullptr, maps.slope);
    sampler(SHADER_LOC_MAP_BRDF, MATERIAL_MAP_BRDF, flat_name, flat);
    material.shader = shader;
    DrawMesh(mesh, material, at);
}
} // namespace viewer
