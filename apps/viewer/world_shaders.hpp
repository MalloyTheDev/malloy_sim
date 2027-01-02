#pragma once

// The shaders of the full look (world_look.cpp), in GLSL 3.30, which every OpenGL
// 3.3 driver has. They are in the program and not in files beside it, so the
// viewer cannot be started without them. Each string is a whole stage, or a piece
// that world_look.cpp puts in front of one.
//
// The methods are standard ones from published work: value noise and its sums for
// the surfaces, a shadow map read at a turning disc of places, ambient shade from
// the depth picture, single scattering along the eye's ray for the air of a world,
// light that runs over by halving the picture, and the filmic curve fitted by
// Krzysztof Narkowicz (2015) for the tones.
namespace viewer::shaders
{
// --- pieces -----------------------------------------------------------------------

inline constexpr const char* version = "#version 330\n";

inline constexpr const char* noise = R"glsl(
float sq(float x) { return x * x; } // pow() of a negative number is undefined

float hash(vec3 p)
{
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}

vec3 hash3(vec3 p)
{
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

float noise(vec3 x)
{
    vec3 i = floor(x);
    vec3 f = fract(x);
    f = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    return mix(mix(mix(hash(i), hash(i + vec3(1, 0, 0)), f.x),
                   mix(hash(i + vec3(0, 1, 0)), hash(i + vec3(1, 1, 0)), f.x), f.y),
               mix(mix(hash(i + vec3(0, 0, 1)), hash(i + vec3(1, 0, 1)), f.x),
                   mix(hash(i + vec3(0, 1, 1)), hash(i + vec3(1, 1, 1)), f.x), f.y), f.z);
}

float layers(vec3 p, int count)
{
    float size = 0.5;
    float sum = 0.0;
    for (int i = 0; i < count; i++)
    {
        sum += size * noise(p);
        p = p * 2.03 + vec3(17.1, 3.7, 9.2);
        size *= 0.5;
    }
    return sum;
}
)glsl";

// The direction that a place on a face of a cube map stands for.
inline constexpr const char* cube_face = R"glsl(
uniform int face;
vec3 face_direction(vec2 p)
{
    if (face == 0) return vec3(1, -p.y, -p.x);
    if (face == 1) return vec3(-1, -p.y, p.x);
    if (face == 2) return vec3(p.x, 1, p.y);
    if (face == 3) return vec3(p.x, -1, -p.y);
    if (face == 4) return vec3(p.x, -p.y, 1);
    return vec3(-p.x, -p.y, -1);
}
)glsl";

// The walls of the room, by the direction they are seen in.
inline constexpr const char* room = R"glsl(
vec3 room(vec3 d)
{
    vec3 c = mix(vec3(0.035, 0.045, 0.065), vec3(0.016, 0.021, 0.034),
                 smoothstep(-0.02, 0.55, d.z));
    return c + vec3(0.035, 0.042, 0.056) * exp(-sq((d.z - 0.02) * 9.0));
}
)glsl";

// --- vertex stages ----------------------------------------------------------------

inline constexpr const char* whole_vertex = R"glsl(
in vec3 vertexPosition;
out vec2 at;
void main()
{
    at = vertexPosition.xy * 0.5 + 0.5;
    gl_Position = vec4(vertexPosition.xy, 1.0, 1.0);
}
)glsl";

inline constexpr const char* mesh_vertex = R"glsl(
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
out vec3 world_place;
out vec3 world_normal;
out vec3 own_place;
out vec3 own_normal;
out vec3 vertex_color;
void main()
{
    own_place = vertexPosition;
    own_normal = vertexNormal;
    vertex_color = vertexColor.rgb;
    world_place = (matModel * vec4(vertexPosition, 1.0)).xyz;
    // Along the normal of the surface also where the three sizes differ.
    mat3 m = mat3(matModel);
    world_normal = m[0] * vertexNormal.x / dot(m[0], m[0]) + m[1] * vertexNormal.y / dot(m[1], m[1]) +
                   m[2] * vertexNormal.z / dot(m[2], m[2]);
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)glsl";

inline constexpr const char* depth_vertex = R"glsl(
in vec3 vertexPosition;
uniform mat4 mvp;
void main() { gl_Position = mvp * vec4(vertexPosition, 1.0); }
)glsl";

inline constexpr const char* depth_fragment = R"glsl(
void main() {}
)glsl";

// A star is a small square that faces the eye, a few pixels wide at any size of
// the picture.
inline constexpr const char* stars_vertex = R"glsl(
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec4 vertexColor;
uniform mat4 view_projection;
uniform vec3 eye;
uniform vec2 pixel;
out vec2 corner;
out vec4 star;
void main()
{
    vec4 p = view_projection * vec4(eye + vertexPosition * 10.0, 1.0);
    corner = vertexTexCoord;
    star = vertexColor;
    p.xy += vertexTexCoord * pixel * (1.15 + 5.5 * star.a) * p.w;
    gl_Position = vec4(p.xy, p.w * 0.999999, p.w);
}
)glsl";

inline constexpr const char* stars_fragment = R"glsl(
in vec2 corner;
in vec4 star;
out vec4 color;
void main()
{
    float r2 = dot(corner, corner);
    color = vec4(star.rgb * (exp(-r2 * 5.0) * (0.25 + 2.6 * star.a)), 0.0);
}
)glsl";

// --- made once --------------------------------------------------------------------

// The maps of one kind of world: its color with what part is sea, and its slopes
// with what part is cloud. Colors are stored as square roots, which spends the
// eight bits where the eye sees steps.
inline constexpr const char* world_map_fragment = R"glsl(
in vec2 at;
layout(location = 0) out vec4 color_sea;
layout(location = 1) out vec4 slope_cloud;
uniform int kind;
uniform float size;

float land(vec3 p)
{
    vec3 w = vec3(layers(p * 1.7 + 3.0, 4), layers(p * 1.7 + 13.0, 4),
                  layers(p * 1.7 + 23.0, 4)) - 0.5;
    return layers(p * 1.55 + w * 1.5 + 5.3, 8);
}

float clouds(vec3 q)
{
    float a = 1.7 * q.z;
    q.xy = mat2(cos(a), -sin(a), sin(a), cos(a)) * q.xy;
    vec3 w = vec3(layers(q * 2.6, 5), layers(q * 2.6 + 7.0, 5), layers(q * 2.6 + 15.0, 5)) - 0.5;
    return smoothstep(0.50, 0.76, layers(q * vec3(3.1, 3.1, 5.2) + w * 3.0, 8));
}

float craters(vec3 p)
{
    float sum = 0.0;
    float finer = 3.0;
    float deep = 1.0;
    for (int k = 0; k < 4; k++)
    {
        vec3 q = p * finer;
        vec3 i = floor(q);
        for (int z = -1; z <= 1; z++)
            for (int y = -1; y <= 1; y++)
                for (int x = -1; x <= 1; x++)
                {
                    vec3 cell = i + vec3(x, y, z);
                    vec3 h = hash3(cell + float(k) * 31.0);
                    float r = 0.18 + 0.34 * h.x * h.x;
                    float d = length(q - (cell + h)) / r;
                    sum += deep * (-0.85 * (1.0 - smoothstep(0.2, 1.0, d)) +
                                   0.55 * exp(-sq((d - 1.05) * 5.5)));
                }
        finer *= 2.15;
        deep *= 0.5;
    }
    return sum;
}

vec3 bands(vec3 p, vec3 a, vec3 b, vec3 thin, float strength)
{
    vec3 w = vec3(layers(p * vec3(3, 3, 9), 5), layers(p * vec3(5, 5, 16) + 7.0, 5), 0.0) - 0.5;
    float across = p.z * 11.0 + w.x * 1.7 * strength + w.y * 0.8 * strength;
    float wide = layers(vec3(across, 1.7, 3.1), 5);
    float fine = layers(vec3(p.xy * 3.0, p.z * 26.0) + w * 2.0, 6);
    vec3 c = mix(a, b, smoothstep(0.3, 0.68, wide));
    c = mix(c, thin, smoothstep(0.55, 0.8, fine) * 0.5 * strength);
    float storm = length((p - normalize(vec3(0.55, -0.75, -0.34))) * vec3(1, 1, 1.9));
    return mix(c, vec3(0.50, 0.20, 0.11), strength * 0.85 * (1.0 - smoothstep(0.13, 0.20, storm)));
}

float height(vec3 p)
{
    if (kind == 2) return craters(p + 2.1) * 0.05 + layers((p + 2.1) * 3.0, 7) * 0.35;
    if (kind == 3) return land(p);
    if (kind == 6) return land(p * 1.2 + 9.0);
    return 0.0;
}

void main()
{
    vec3 p = normalize(face_direction(at * 2.0 - 1.0));
    vec3 c = vec3(0.5);
    float sea = 0.0;
    float cloud = 0.0;
    float h = height(p);
    vec3 slope = vec3(0);
    if (kind == 2 || kind == 3 || kind == 6)
    {
        float e = max(0.0035, 1.5 / size);
        slope = vec3(height(p + vec3(e, 0, 0)) - h, height(p + vec3(0, e, 0)) - h,
                     height(p + vec3(0, 0, e)) - h) / e;
        slope -= p * dot(slope, p);
    }
    if (kind == 2) // rock
    {
        vec3 q = p + 2.1;
        c = vec3(0.46, 0.43, 0.40) * mix(0.55, 1.0, smoothstep(0.42, 0.62, layers(q * 1.5 + 2.0, 5))) *
            (0.85 + 0.5 * layers(q * 9.0, 4));
        slope *= 0.62;
    }
    else if (kind == 3) // ocean
    {
        const float shore = 0.515;
        float dry = smoothstep(shore, shore + 0.006, h);
        float north = abs(p.z);
        float moist = layers(p * 3.0 + 40.0, 5);
        vec3 green = mix(vec3(0.035, 0.085, 0.022), vec3(0.11, 0.14, 0.045), moist);
        vec3 ground = mix(green, vec3(0.36, 0.25, 0.13),
                          smoothstep(0.42, 0.60, moist + 0.18 * (1.0 - smoothstep(0.0, 0.5, abs(north - 0.33) * 2.0))));
        ground = mix(ground, vec3(0.20, 0.16, 0.12), smoothstep(0.60, 0.70, h));
        ground = mix(ground, vec3(0.75), smoothstep(0.72, 0.78, h));
        ground = mix(ground, vec3(0.80, 0.85, 0.9), smoothstep(0.80, 0.90, north + 0.24 * (h - 0.5)));
        vec3 water = mix(vec3(0.0045, 0.018, 0.060), vec3(0.012, 0.085, 0.14),
                         pow(smoothstep(shore - 0.16, shore, h), 2.5));
        water = mix(water, vec3(0.70, 0.78, 0.84), smoothstep(0.90, 0.95, north + 0.10 * (moist - 0.5)));
        c = mix(water, ground, dry);
        sea = 1.0 - dry;
        slope *= 0.10 * dry;
        cloud = clouds(p);
    }
    else if (kind == 4) // giant
        c = bands(p, vec3(0.34, 0.22, 0.13), vec3(0.60, 0.46, 0.31), vec3(0.19, 0.095, 0.05), 1.0);
    else if (kind == 5) // star
        c = vec3(0.55 + 0.75 * layers(p * 9.0, 6));
    else if (kind == 6) // desert
    {
        c = mix(vec3(0.20, 0.065, 0.028), vec3(0.50, 0.22, 0.10), smoothstep(0.38, 0.62, h));
        c = mix(c, vec3(0.85, 0.86, 0.88), smoothstep(0.86, 0.92, abs(p.z) + 0.1 * (h - 0.5)));
        slope *= 0.16;
    }
    else if (kind == 7) // ice
        c = bands(p, vec3(0.045, 0.15, 0.34), vec3(0.09, 0.28, 0.48), vec3(0.35, 0.55, 0.70), 0.35);
    else if (kind == 8) // cloud
    {
        vec3 q = p;
        float a = 2.2 * p.z * p.z;
        q.xy = mat2(cos(a), -sin(a), sin(a), cos(a)) * q.xy;
        c = mix(vec3(0.50, 0.33, 0.15), vec3(0.86, 0.72, 0.46),
                smoothstep(0.3, 0.7, layers(q * vec3(1.6, 1.6, 6.0) + layers(q * 3.0, 5) * 1.3, 6)));
    }
    color_sea = vec4(sqrt(clamp(c, 0.0, 1.0)), sea);
    slope_cloud = vec4(slope * 0.5 + 0.5, cloud);
}
)glsl";

// The band of far stars and dust round the sky.
inline constexpr const char* sky_map_fragment = R"glsl(
in vec2 at;
layout(location = 0) out vec4 color;
void main()
{
    vec3 d = normalize(face_direction(at * 2.0 - 1.0));
    float from_plane = dot(d, normalize(vec3(0.32, 0.66, 0.64)));
    vec3 w = vec3(layers(d * 2.1 + 1.0, 4), layers(d * 2.1 + 8.0, 4), layers(d * 2.1 + 15.0, 4)) - 0.5;
    float bent = from_plane + w.x * 0.16;
    float band = exp(-bent * bent * 22.0);
    float core = exp(-bent * bent * 110.0);
    float cloud = layers(d * 4.5 + w * 1.6 + 3.0, 7);
    float fine = layers(d * 13.0 + w * 2.0 + 9.0, 6);
    float dust = smoothstep(0.47, 0.66, layers(d * 6.3 + w * 2.4 + 21.0, 7)) *
                 exp(-sq((from_plane + 0.035 + w.y * 0.13) * 6.5));
    float glow = band * smoothstep(0.25, 0.80, cloud) * (0.55 + 0.9 * fine) +
                 core * 0.34 * smoothstep(0.3, 0.75, cloud);
    vec3 c = mix(vec3(0.13, 0.19, 0.33), vec3(0.34, 0.25, 0.17),
                 smoothstep(0.15, 0.8, core * cloud * 1.92)) * glow * 0.145;
    c *= 1.0 - 0.93 * dust;
    c += vec3(0.22, 0.05, 0.09) * pow(layers(d * 9.0 + 40.0, 5), 5.0) * band * 0.9;
    color = vec4(sqrt(c + vec3(0.0016, 0.0022, 0.0045)), 1.0);
}
)glsl";

// The ring of a giant, from its inner edge to its outer one.
inline constexpr const char* ring_map_fragment = R"glsl(
in vec2 at;
out vec4 color;
void main()
{
    float x = at.x;
    float r = x + 1.35;
    float gap = smoothstep(0.0, 0.012, abs(x - 0.62) - 0.018);
    float thick = smoothstep(0.0, 0.04, x) * (1.0 - smoothstep(0.95, 1.0, x)) *
                  (0.35 + 0.75 * layers(vec3(r * 38.0, 2, 5), 5)) * gap;
    color = vec4(sqrt(vec3(0.46, 0.37, 0.27) * (0.35 + 0.9 * layers(vec3(r * 22.0, 5, 1), 4))), thick);
}
)glsl";

// --- the picture ------------------------------------------------------------------

inline constexpr const char* space_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform mat4 from_screen;
uniform vec3 eye;
uniform samplerCube sky_map;
void main()
{
    vec4 far = from_screen * vec4(at * 2.0 - 1.0, 1.0, 1.0);
    vec3 c = texture(sky_map, normalize(far.xyz / far.w - eye)).rgb;
    color = vec4(c * c, 1.0);
}
)glsl";

inline constexpr const char* room_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform mat4 from_screen;
uniform vec3 eye;
void main()
{
    vec4 far = from_screen * vec4(at * 2.0 - 1.0, 1.0, 1.0);
    color = vec4(room(normalize(far.xyz / far.w - eye)), 1.0);
}
)glsl";

// Balls, blocks and floors, lit by one light with a soft shadow and by the room.
inline constexpr const char* solid_fragment = R"glsl(
in vec3 world_place;
in vec3 world_normal;
in vec3 own_place;
in vec3 own_normal;
in vec3 vertex_color;
out vec4 color;
uniform vec3 eye;
uniform vec3 to_light;    // or, when there is a lamp, unused
uniform vec4 lamp;        // a place, and whether the light comes from there
uniform vec3 tint;
uniform int surface;      // 0 plain, 1 striped, 2 wood, 3 floor, 4 the color of the vertex
uniform mat4 light_matrix;
uniform sampler2D shadow_map;
uniform float texel;
uniform float dim;        // what is left of the light of the room, for space
uniform vec4 floors[8];   // the planes, normal and offset
uniform int floor_count;
uniform int own_floor;
uniform vec3 floor_u;
uniform vec3 floor_v;
uniform vec3 middle;
uniform vec3 foot;        // the point of this floor nearest the target
uniform vec4 floor_grid;  // the offsets along u and v, the spacing, and the reach

float lines(vec2 p, float spacing, float width)
{
    vec2 q = abs(fract(p / spacing - 0.5) - 0.5) * spacing;
    vec2 f = max(fwidth(p), vec2(1e-6));
    vec2 l = (1.0 - smoothstep(vec2(width), vec2(width) + f * 1.2, q)) *
             min(vec2(1.0), vec2(3.0 * width) / f + 0.25);
    vec2 clear = 1.0 - smoothstep(vec2(0.25), vec2(0.6), f / spacing); // too fine to draw
    return max(l.x * clear.x, l.y * clear.y);
}

float lit_part(vec3 p, vec3 n, vec3 s)
{
    vec4 q = light_matrix * vec4(p + n * 0.006, 1.0);
    vec3 k = q.xyz / q.w * 0.5 + 0.5;
    if (any(greaterThan(abs(k - 0.5), vec3(0.499)))) return 1.0;
    float turn = hash(vec3(gl_FragCoord.xy, 1.0)) * 6.2832;
    float bias = 0.0004 + 0.0012 * (1.0 - dot(n, s));
    float sum = 0.0;
    for (int i = 0; i < 16; i++)
    {
        float t = sqrt((float(i) + 0.5) / 16.0);
        float a = turn + float(i) * 2.39996;
        sum += step(k.z - bias, texture(shadow_map, k.xy + vec2(cos(a), sin(a)) * t * texel * 3.2).r);
    }
    return sum / 16.0;
}

// A color as it is on the screen, made a part of the light that comes back.
vec3 part_of(vec3 c) { return pow(c, vec3(2.2)) * 0.9; }

void main()
{
    vec3 n = normalize(world_normal);
    vec3 s = lamp.w > 0.5 ? normalize(lamp.xyz - world_place) : normalize(to_light);
    vec3 d = normalize(world_place - eye);
    float away = length(world_place - eye);
    vec3 base = tint;
    float gloss = 0.1;
    float tight = 30.0;
    float mirror = 0.02;
    float mirror_part = 0.3;
    float solid = 1.0;
    if (surface == 0 || surface == 4)
    {
        base = part_of(surface == 4 ? vertex_color : tint);
        gloss = 0.6;
        tight = 90.0;
        mirror = 0.04;
        mirror_part = 0.8;
    }
    else if (surface == 1)
    {
        vec3 l = normalize(own_normal);
        vec2 w = max(fwidth(l.xz), vec2(1e-4));
        float plain = smoothstep(0.11 - w.y, 0.11 + w.y, abs(l.z)) *
                      smoothstep(0.11 - w.x, 0.11 + w.x, abs(l.x));
        base = part_of(mix(vec3(0.92), tint, plain));
        gloss = 0.9;
        tight = 140.0;
        mirror = 0.045;
        mirror_part = 1.0;
    }
    else if (surface == 2)
    {
        float grain = noise(own_place * vec3(2, 22, 22) + tint.x * 90.0) * 0.5 +
                      noise(own_place * vec3(5, 60, 60)) * 0.5;
        base = part_of(tint) * (0.55 + 0.75 * grain);
        gloss = 0.25;
        mirror_part = 0.25;
    }
    else
    {
        vec2 p = vec2(dot(world_place - foot, floor_u), dot(world_place - foot, floor_v)) + floor_grid.xy;
        float cell = floor_grid.z;
        base = (vec3(0.062, 0.070, 0.090) * (0.93 + 0.14 * noise(vec3(p * 12.0, 1.0))) +
                    vec3(0.030, 0.036, 0.048) * lines(p, cell, cell * 0.006) +
                    vec3(0.022, 0.027, 0.036) * lines(p, cell / 5.0, cell * 0.0025) *
                        (1.0 - smoothstep(1.5, 5.0, away))) * 0.34;
        gloss = 0.12;
        mirror_part = 0.35;
        // Where another floor is above this one there is nothing to stand on.
        for (int i = 0; i < floor_count; i++)
            if (i != own_floor && dot(floors[i].xyz, world_place) < floors[i].w - 1e-4) discard;
        if (floor_grid.w > 0.0)
            solid = 1.0 - smoothstep(0.75, 1.0, length(world_place - middle) / floor_grid.w);
    }
    float facing = max(dot(n, s), 0.0);
    float light = facing > 0.0 && dim > 0.5 ? lit_part(world_place, n, s) : 1.0;
    vec3 c = base * (facing * light * vec3(1.0, 0.95, 0.87) * 2.9 +
                     vec3(0.36, 0.44, 0.58) * 0.95 * (0.62 + 0.38 * n.z) * dim);
    vec3 half_way = normalize(s - d);
    c += light * gloss * pow(max(dot(n, half_way), 0.0), tight) * vec3(1.2, 1.14, 1.08);
    float glance = mix(mirror, 1.0, pow(1.0 - clamp(dot(-d, n), 0.0, 1.0), 5.0)) * mirror_part * dim;
    c = mix(c, room(reflect(d, n)), glance);
    if (surface == 3 && floor_grid.w <= 0.0) // the far end of the floor is the wall
        c = mix(c, room(normalize(vec3(d.xy, 0.0))), 1.0 - exp(-max(away - 3.0, 0.0) * 0.16));
    color = vec4(c * solid, solid);
}
)glsl";

// Water that is looked into, and glass.
inline constexpr const char* clear_fragment = R"glsl(
in vec3 world_place;
in vec3 world_normal;
out vec4 color;
uniform vec3 eye;
uniform vec3 to_light;
uniform vec3 tint;
uniform float hides; // how much of what is behind it, seen straight on
void main()
{
    vec3 d = normalize(world_place - eye);
    vec3 n = normalize(world_normal);
    if (dot(n, d) > 0.0) n = -n;
    vec3 s = normalize(to_light);
    float grazing = pow(1.0 - clamp(dot(-d, n), 0.0, 1.0), 3.0);
    float part = mix(hides, 1.0, 0.55 * grazing);
    vec3 own = pow(tint, vec3(2.2)) * (0.75 + 1.1 * max(dot(n, s), 0.0));
    vec3 shine = vec3(1.2, 1.14, 1.08) * 0.7 * pow(max(dot(n, normalize(s - d)), 0.0), 120.0);
    float mirror = 0.04 + 0.6 * grazing;
    color = vec4(own * part * (1.0 - mirror) + room(reflect(d, n)) * mirror + shine, part);
}
)glsl";

// The lines under a scene that nothing holds up.
inline constexpr const char* faint_floor_fragment = R"glsl(
in vec3 world_place;
out vec4 color;
uniform vec3 eye;
uniform vec3 floor_u;
uniform vec3 floor_v;
uniform vec3 middle;
uniform vec3 foot;
uniform vec4 floor_grid;
void main()
{
    vec2 p = vec2(dot(world_place - foot, floor_u), dot(world_place - foot, floor_v)) + floor_grid.xy;
    vec2 f = max(fwidth(p), vec2(1e-6));
    vec2 q = abs(fract(p / floor_grid.z - 0.5) - 0.5) * floor_grid.z;
    vec2 l = (1.0 - smoothstep(vec2(0.0), f * 1.5, q)) *
             (1.0 - smoothstep(vec2(0.2), vec2(0.5), f / floor_grid.z));
    float a = max(l.x, l.y) * 0.32 * (1.0 - smoothstep(1.2, 4.5, length(world_place - middle)));
    color = vec4(vec3(0.16, 0.20, 0.28) * a, a * 0.5);
}
)glsl";

inline constexpr const char* world_fragment = R"glsl(
in vec3 world_place;
in vec3 own_place;
out vec4 color;
uniform samplerCube color_map;
uniform samplerCube slope_map;
uniform mat4 matModel;
uniform vec3 eye;
uniform vec3 center;
uniform float radius;
uniform vec3 star;
uniform int kind;
uniform vec4 others[16]; // what can stand in the light, place and radius
uniform int other_count;
uniform vec4 ring;       // its axis, and whether there is one
uniform sampler2D ring_map;
void main()
{
    vec3 own = normalize(own_place);
    vec3 up = normalize(world_place - center);
    vec3 p = center + up * radius;
    vec3 s = normalize(star - p);
    vec3 d = normalize(p - eye);
    mat3 turn = mat3(matModel);
    turn[0] = normalize(turn[0]);
    turn[1] = normalize(turn[1]);
    turn[2] = normalize(turn[2]);
    vec4 a = texture(color_map, own);
    vec4 b = texture(slope_map, own);
    vec3 base = a.rgb * a.rgb;
    if (kind == 5)
    {
        float front = max(dot(up, -d), 0.0);
        color = vec4(mix(vec3(1.5, 0.52, 0.14), vec3(3.0, 2.0, 0.95), pow(front, 0.7)) * base * 2.1, 1.0);
        return;
    }
    vec3 n = normalize(up - turn * ((b.xyz - 0.5) * 2.0));
    float facing = max(dot(n, s), 0.0);
    float height = dot(up, s); // of the star over the horizon
    vec3 c;
    if (kind == 3)
    {
        float cloud = b.w;
        float cloud_shade = texture(slope_map, normalize(own + 0.022 * (transpose(turn) * s))).w;
        float day = smoothstep(-0.05, 0.22, height);
        vec3 sunlight = mix(vec3(1.3, 0.55, 0.25), vec3(1.0), smoothstep(0.0, 0.35, height)) * 3.1;
        c = base * facing * day * sunlight * (1.0 - 0.62 * cloud_shade);
        float k = max(dot(n, normalize(s - d)), 0.0);
        c += a.w * (1.0 - cloud_shade) * day *
             (vec3(1.0, 0.86, 0.66) * pow(k, 120.0) * 1.9 + vec3(0.5, 0.6, 0.7) * pow(k, 14.0) * 0.10);
        vec3 white = vec3(0.92, 0.94, 0.97) * max(height * 0.95 + 0.05, 0.0) * day * sunlight * 0.72 *
                     (0.72 + 0.55 * clamp((cloud - cloud_shade) * 1.3 + 0.5, 0.0, 1.0));
        c = mix(c, white, cloud * 0.93) + base * vec3(0.030, 0.042, 0.070);
    }
    else if (kind == 2)
        c = base * facing * smoothstep(-0.02, 0.10, height) * 2.0 + base * 0.0035;
    else
        c = base * facing * smoothstep(-0.04, 0.17, height) * 2.4;
    c += base * vec3(0.020, 0.024, 0.032); // so that the night side can be found
    c += vec3(0.006, 0.0085, 0.014) * (0.3 + 0.7 * max(dot(up, -d), 0.0));
    for (int i = 0; i < other_count; i++)
    {
        vec3 v = others[i].xyz - p;
        float along = dot(v, s);
        if (along > 0.0)
            c *= mix(0.10, 1.0, smoothstep(0.72, 1.25, length(v - along * s) / others[i].w));
    }
    if (ring.w > 0.5)
    {
        float level = dot(s, ring.xyz);
        float k = abs(level) > 1e-4 ? dot(center - p, ring.xyz) / level : -1.0;
        float r = length(p + s * k - center) / radius;
        if (k > 0.0 && r > 1.35 && r < 2.35) c *= 1.0 - 0.75 * texture(ring_map, vec2(r - 1.35, 0.5)).a;
    }
    color = vec4(c, 1.0);
}
)glsl";

// The air of a world, over its ball and beyond its edge.
inline constexpr const char* air_fragment = R"glsl(
in vec3 world_place;
out vec4 color;
uniform vec3 eye;
uniform vec3 center;
uniform float radius;
uniform vec3 star;
uniform vec3 tint;
uniform float thick;  // 1 for air that hides what is behind it, 0 for a thin haze
uniform float inside; // 1 when this is drawn over the ball, 0 beyond its edge
void main()
{
    const float top = 1.055;
    vec3 d = normalize(world_place - eye);
    vec3 c = (eye - center) / radius;
    vec3 s = normalize(star - center);
    float b = dot(c, d);
    vec3 near = c - b * d;
    float off = dot(near, near);
    float h = top * top - off;
    if (h < 0.0) discard;
    h = sqrt(h);
    float from = max(-b - h, 0.0);
    float to = -b + h;
    float ground = 1.0 - off;
    bool hit = ground > 0.0;
    if (hit) to = -b - sqrt(ground);
    if (hit != (inside > 0.5)) discard;
    const int count = 14;
    float piece = (to - from) / float(count);
    float passed = 0.0;
    vec3 sum = vec3(0);
    for (int i = 0; i < count; i++)
    {
        vec3 p = c + d * (from + piece * (float(i) + 0.5));
        float r = length(p);
        float density = exp(-(r - 1.0) / 0.0125);
        passed += density * piece;
        float up = dot(p / r, s);
        sum += density * piece * smoothstep(-0.20, 0.16, up) *
               mix(vec3(1.25, 0.50, 0.20), vec3(1.0), smoothstep(-0.06, 0.30, up)) *
               exp(-vec3(0.9, 2.1, 4.6) * passed * 1.6);
    }
    float angle = dot(d, s);
    vec3 glow = sum * vec3(1.5, 3.9, 9.6) * 1.1625 * (1.0 + angle * angle);
    if (thick > 0.5)
        color = vec4(glow * (hit ? 0.5 : 1.0), 1.0 - mix(1.0, exp(-passed * 2.3), hit ? 0.35 : 0.9));
    else
        color = vec4(tint * dot(glow, vec3(0.2, 0.3, 0.5)) * (hit ? 0.10 : 0.35), 0.0);
}
)glsl";

inline constexpr const char* ring_fragment = R"glsl(
in vec3 world_place;
out vec4 color;
uniform vec3 center;
uniform float radius;
uniform vec3 star;
uniform sampler2D ring_map;
void main()
{
    float r = length(world_place - center) / radius;
    if (r < 1.35 || r > 2.35) discard;
    vec4 t = texture(ring_map, vec2(r - 1.35, 0.5));
    vec3 s = normalize(star - world_place);
    vec3 v = center - world_place;
    float along = dot(v, s);
    float light = along > 0.0 ? smoothstep(0.94, 1.04, length(v - along * s) / radius) : 1.0;
    float a = t.a * 0.9;
    color = vec4(t.rgb * t.rgb * 1.5 * light * a, a);
}
)glsl";

// The glow round a star, on a card that faces the eye.
inline constexpr const char* corona_fragment = R"glsl(
in vec3 own_place;
out vec4 color;
uniform float size;
void main()
{
    float x = length(own_place.xz) * size;
    if (x > size) discard;
    float fade = 1.0 - smoothstep(size * 0.55, size, x);
    float from_edge = max(x - 1.0, 0.0);
    color = vec4(vec3(1.0, 0.72, 0.40) *
                     (1.6 * exp(-from_edge * 3.2) + 0.22 * exp(-from_edge * 0.8) + 0.020 * exp(-x * 0.16)) *
                     (x < 1.0 ? 0.25 : 1.0) * fade, 0.0);
}
)glsl";

inline constexpr const char* ribbon_fragment = R"glsl(
in vec2 fragTexCoord;
in vec4 fragColor;
out vec4 color;
void main()
{
    float from_middle = abs(fragTexCoord.y * 2.0 - 1.0);
    float a = fragColor.a * (1.0 - smoothstep(0.35, 1.0, from_middle));
    color = vec4(fragColor.rgb * fragColor.rgb * a * 1.25, a);
}
)glsl";

// --- the picture as a whole -------------------------------------------------------

// Shade where things come close together, from the depths alone.
inline constexpr const char* contact_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform sampler2D depth_map;
uniform vec2 near_far;
uniform vec2 half_angle; // tangents, across and up
uniform float lift;
uniform float reach;

float depth_at(vec2 u)
{
    float z = texture(depth_map, u).r * 2.0 - 1.0;
    return 2.0 * near_far.x * near_far.y / (near_far.y + near_far.x - z * (near_far.y - near_far.x));
}

vec3 place_at(vec2 u)
{
    float z = depth_at(u);
    return vec3((u * 2.0 - 1.0 - vec2(0.0, lift)) * half_angle * z, -z);
}

void main()
{
    vec3 p = place_at(at);
    vec3 along = dFdx(p); // before any way out, or they are not defined
    vec3 across = dFdy(p);
    if (-p.z > min(near_far.y * 0.5, reach * 90.0))
    {
        color = vec4(1.0);
        return;
    }
    vec3 n = normalize(cross(along, across));
    float turn = hash(vec3(gl_FragCoord.xy, 3.0)) * 6.2832;
    float sum = 0.0;
    for (int i = 0; i < 14; i++)
    {
        float t = (float(i) + 0.5) / 14.0;
        float a = turn + float(i) * 2.39996;
        vec3 v = place_at(at + vec2(cos(a), sin(a)) * t * reach / (-p.z) / half_angle * 0.5) - p;
        float l = length(v);
        sum += max(dot(n, v) / max(l, 1e-5) - 0.12, 0.0) * (1.0 - smoothstep(0.0, 1.0, l / reach - 0.2));
    }
    float far = smoothstep(reach * 45.0, reach * 90.0, -p.z);
    color = vec4(vec3(mix(clamp(1.0 - 1.9 * sum / 14.0, 0.0, 1.0), 1.0, far)), 1.0);
}
)glsl";

// Half the size, and at first only what is brighter than `cut`.
inline constexpr const char* halve_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform sampler2D source;
uniform vec2 pixel;
uniform float cut;
void main()
{
    vec3 c = vec3(0);
    for (int y = -1; y <= 1; y++)
        for (int x = -1; x <= 1; x++)
        {
            vec3 t = texture(source, at + vec2(x, y) * pixel).rgb;
            if (any(isnan(t)) || any(isinf(t))) t = vec3(0);
            c += clamp(t, 0.0, 24.0) * (x == 0 ? 2.0 : 1.0) * (y == 0 ? 2.0 : 1.0);
        }
    c /= 16.0;
    if (cut > 0.0)
    {
        float l = max(c.r, max(c.g, c.b));
        c *= max(l - cut, 0.0) / max(l, 1e-4);
    }
    color = vec4(c, 1.0);
}
)glsl";

inline constexpr const char* tone_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform sampler2D source;
uniform sampler2D glow0;
uniform sampler2D glow1;
uniform sampler2D glow2;
uniform sampler2D glow3;
uniform sampler2D glow4;
uniform sampler2D contact;
uniform vec2 contact_pixel;
uniform float contact_part;
uniform float exposure;
vec3 film(vec3 x)
{
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}
void main()
{
    vec3 c = texture(source, at).rgb;
    float shade = 0.0;
    for (int y = -2; y <= 1; y++)
        for (int x = -2; x <= 1; x++) shade += texture(contact, at + (vec2(x, y) + 0.5) * contact_pixel).r;
    c *= mix(1.0, shade / 16.0, contact_part);
    c += (texture(glow0, at).rgb * 0.30 + texture(glow1, at).rgb * 0.26 + texture(glow2, at).rgb * 0.22 +
          texture(glow3, at).rgb * 0.20 + texture(glow4, at).rgb * 0.20) * 0.34;
    float v = length(at - 0.5);
    c = film(c * exposure * (1.0 - 0.40 * v * v));
    c = pow(c, vec3(1.0 / 2.2));
    c += (hash(vec3(gl_FragCoord.xy, 9.0)) - 0.5) / 255.0; // no bands in the dark parts
    color = vec4(c, dot(c, vec3(0.299, 0.587, 0.114)));
}
)glsl";

// Where the brightness jumps, blend along the edge.
inline constexpr const char* edge_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform sampler2D source;
uniform vec2 pixel;
void main()
{
    vec4 m = texture(source, at);
    float n = texture(source, at + vec2(0, pixel.y)).a;
    float s = texture(source, at - vec2(0, pixel.y)).a;
    float e = texture(source, at + vec2(pixel.x, 0)).a;
    float w = texture(source, at - vec2(pixel.x, 0)).a;
    float high = max(m.a, max(max(n, s), max(e, w)));
    float low = min(m.a, min(min(n, s), min(e, w)));
    if (high - low < max(0.03, high * 0.10))
    {
        color = vec4(m.rgb, 1.0);
        return;
    }
    float ne = texture(source, at + pixel).a;
    float sw = texture(source, at - pixel).a;
    float nw = texture(source, at + vec2(-pixel.x, pixel.y)).a;
    float se = texture(source, at + vec2(pixel.x, -pixel.y)).a;
    vec2 g = vec2((ne + 2.0 * e + se) - (nw + 2.0 * w + sw), (nw + 2.0 * n + ne) - (sw + 2.0 * s + se));
    vec2 along = normalize(vec2(-g.y, g.x) + 1e-6);
    vec3 sum = vec3(0);
    float whole = 0.0;
    for (int i = -3; i <= 3; i++)
    {
        float part = exp(-float(i * i) * 0.16);
        sum += texture(source, at + along * pixel * float(i) * 0.9).rgb * part;
        whole += part;
    }
    color = vec4(mix(m.rgb, sum / whole, clamp((high - low) * 6.0, 0.0, 1.0) * 0.85), 1.0);
}
)glsl";
} // namespace viewer::shaders
