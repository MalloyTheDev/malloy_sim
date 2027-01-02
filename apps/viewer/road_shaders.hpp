#pragma once

// The shaders of a road and its land (road_look.cpp). As in world_shaders.hpp each string is
// a whole stage or a piece, and the methods are standard ones: value noise for the surfaces, a
// shadow map read at a turning disc of places, light from the sun and the sky, and haze that
// grows with the distance.
namespace viewer::shaders
{
// The sky by the direction it is seen in, with the sun at `sun`.
inline constexpr const char* day = R"glsl(
vec3 day(vec3 d, vec3 sun)
{
    float up = max(d.z, 0.0);
    vec3 c = mix(vec3(0.60, 0.74, 0.88), vec3(0.15, 0.34, 0.72), pow(up, 0.55));
    c += vec3(0.55, 0.45, 0.30) * pow(max(dot(d, sun), 0.0), 24.0) * 0.35;
    return d.z < 0.0 ? mix(c, vec3(0.30, 0.34, 0.24), smoothstep(0.0, 0.10, -d.z)) : c;
}
vec3 day_with_clouds(vec3 d, vec3 sun)
{
    vec3 c = day(d, sun);
    if (d.z > 0.0)
    {
        vec2 p = d.xy / (d.z + 0.14);
        float thick = layers(vec3(p * 1.05, 4.0), 6);
        float lit = layers(vec3(p * 1.05 + sun.xy * 0.18, 4.0), 5);
        float cloud = smoothstep(0.50, 0.74, thick) * smoothstep(0.02, 0.24, d.z);
        c = mix(c, vec3(1.0, 1.0, 1.02) * (0.98 - 0.35 * smoothstep(0.45, 0.8, lit)), cloud * 0.88);
    }
    return c;
}
)glsl";

inline constexpr const char* day_fragment = R"glsl(
in vec2 at;
out vec4 color;
uniform mat4 from_screen;
uniform vec3 eye;
uniform vec3 to_light;
void main()
{
    vec4 far = from_screen * vec4(at * 2.0 - 1.0, 1.0, 1.0);
    color = vec4(day_with_clouds(normalize(far.xyz / far.w - eye), to_light), 1.0);
}
)glsl";

inline constexpr const char* outdoors_vertex = R"glsl(
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec2 vertexTexCoord;
uniform mat4 mvp;
uniform mat4 matModel;
out vec3 world_place;
out vec3 world_normal;
out vec3 own_place;
out vec3 own_normal;
out vec2 marks;
void main()
{
    own_place = vertexPosition;
    own_normal = vertexNormal;
    marks = vertexTexCoord;
    world_place = (matModel * vec4(vertexPosition, 1.0)).xyz;
    mat3 m = mat3(matModel);
    world_normal = m[0] * vertexNormal.x / dot(m[0], m[0]) + m[1] * vertexNormal.y / dot(m[1], m[1]) +
                   m[2] * vertexNormal.z / dot(m[2], m[2]);
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)glsl";

// Everything that stands outdoors. `own_place` is in meters, which the patterns go by.
inline constexpr const char* outdoors_fragment = R"glsl(
in vec3 world_place;
in vec3 world_normal;
in vec3 own_place;
in vec3 own_normal;
in vec2 marks;
out vec4 color;
uniform vec3 eye;
uniform vec3 to_light;
uniform vec3 tint;
uniform int surface;      // 0 ground, 1 road, 2 painted metal, 3 leaves, 4 bark, 5 car, 6 wheel
uniform mat4 light_matrix;
uniform sampler2D shadow_map;
uniform float texel;
uniform float meter;      // in the units of the picture
uniform float half_width; // of the road, and how many lanes it has
uniform float lanes;
uniform float clear_to;   // m: how far one sees before the haze has most of it

float lit_part(vec3 p, vec3 n)
{
    vec4 q = light_matrix * vec4(p + n * 0.03 * meter, 1.0);
    vec3 k = q.xyz / q.w * 0.5 + 0.5;
    float edge = max(max(abs(k.x - 0.5), abs(k.y - 0.5)), abs(k.z - 0.5));
    if (edge > 0.499) return 1.0;
    float turn = hash(vec3(gl_FragCoord.xy, 1.0)) * 6.2832;
    float sum = 0.0;
    for (int i = 0; i < 12; i++)
    {
        float t = sqrt((float(i) + 0.5) / 12.0);
        float a = turn + float(i) * 2.39996;
        sum += step(k.z - 0.0006, texture(shadow_map, k.xy + vec2(cos(a), sin(a)) * t * texel * 2.2).r);
    }
    return mix(sum / 12.0, 1.0, smoothstep(0.44, 0.499, edge));
}

// Whether a place is within `half_wide` of a line, with a soft edge of a pixel.
float on_line(float from_line, float half_wide, float w)
{
    return (1.0 - smoothstep(half_wide, half_wide + w * 1.2, abs(from_line))) *
           min(1.0, 2.0 * half_wide / w + 0.15);
}
float on_line(float from_line, float half_wide)
{
    return on_line(from_line, half_wide, max(fwidth(from_line), 1e-4));
}

void main()
{
    vec3 n = normalize(world_normal);
    vec3 d = normalize(world_place - eye);
    float away = length(world_place - eye) / meter;
    vec3 p = own_place;
    vec3 base = tint;
    float gloss = 0.0;
    float tight = 30.0;
    float mirror = 0.0;
    float through = 0.0; // light that comes through leaves
    vec3 glow = vec3(0.0);
    if (surface == 0)
    {
        float wide = layers(vec3(p.xy * 0.035, 1.0), 5);
        float tufts = layers(vec3(p.xy * 0.9, 2.0), 4);
        float blades = noise(vec3(p.xy * vec2(26.0, 9.0), 3.0)) * 0.6 + noise(vec3(p.xy * 47.0, 5.0)) * 0.4;
        blades = mix(blades, 0.5, smoothstep(12.0, 60.0, away));
        vec3 grass = mix(vec3(0.085, 0.150, 0.026), vec3(0.200, 0.245, 0.055), smoothstep(0.30, 0.68, wide));
        grass *= 0.62 + 0.46 * tufts + 0.40 * blades;
        float stones = mix(noise(vec3(p.xy * 21.0, 7.0)), 0.5, smoothstep(15.0, 50.0, away));
        vec3 gravel = vec3(0.40, 0.345, 0.265) * (0.62 + 0.35 * layers(vec3(p.xy * 3.0, 8.0), 3) + 0.42 * stones);
        base = mix(gravel, grass, smoothstep(1.5, 3.9, marks.x + (tufts - 0.47) * 3.4));
        n = normalize(n + vec3(tufts - 0.47, blades - 0.5, 0.0) * 0.22 * (1.0 - smoothstep(20.0, 90.0, away)));
    }
    else if (surface == 1)
    {
        float grit = mix(noise(vec3(p.xy * 33.0, 1.0)), 0.5, smoothstep(6.0, 30.0, away));
        float worn = layers(vec3(marks * vec2(0.05, 0.9), 2.0), 4);
        base = vec3(0.060, 0.063, 0.070) * (0.66 + 0.34 * grit + 0.42 * worn);
        float outer = half_width - 0.5;
        float paint = max(on_line(marks.y - outer, 0.075), on_line(marks.y + outer, 0.075));
        float lane = 2.0 * outer / lanes;
        float in_lane = marks.y + outer;
        float k = floor(in_lane / lane + 0.5);
        float w = max(fwidth(marks.x), 1e-4); // out here, where every pixel has its neighbors
        float v = max(fwidth(marks.y), 1e-4);
        if (k > 0.5 && k < lanes - 0.5)
        {
            float s = mod(marks.x, 12.0) - 1.5;
            paint = max(paint, on_line(in_lane - k * lane, 0.06, v) * (1.0 - smoothstep(1.5, 1.5 + w, abs(s))));
        }
        base = mix(base, vec3(0.74, 0.74, 0.72) * (0.86 + 0.2 * grit), paint * 0.92);
        gloss = 0.10;
        tight = 18.0;
        mirror = 0.05;
    }
    else if (surface == 2)
    {
        base = tint;
        gloss = 0.25;
        mirror = 0.06;
    }
    else if (surface == 3)
    {
        float leaves = mix(noise(p * 46.0) * 0.55 + noise(p * 23.0) * 0.45, 0.5, smoothstep(40.0, 160.0, away));
        base = tint * (0.55 + 0.9 * leaves) * mix(0.55, 1.15, smoothstep(0.25, 0.95, p.z));
        n = normalize(n + (vec3(leaves, noise(p * 41.0 + 9.0), noise(p * 37.0 + 4.0)) - 0.5) * 0.9);
        through = 0.35;
    }
    else if (surface == 4)
        base = tint * (0.7 + 0.6 * noise(p * vec3(60.0, 60.0, 9.0)));
    else if (surface == 5)
    {
        vec3 o = normalize(own_normal);
        float side = abs(p.y);
        base = tint;
        gloss = 1.1;
        tight = 220.0;
        mirror = 0.05;
        float soft = max(fwidth(p.x) + fwidth(p.z), 1e-4);
        // The top of the cabin over the middle of the car, as land.cpp has it nearly.
        float from_roof = p.z - 0.955;
        float flank = step(0.45, abs(o.y));
        // Side windows, with a pillar between the doors and a line of paint round them.
        float front_of = mix(0.93, 0.36, clamp(from_roof / 0.40, 0.0, 1.0));
        float back_of = mix(-1.45, -0.86, clamp(from_roof / 0.38, 0.0, 1.0));
        float window = smoothstep(0.0, soft, from_roof) * (1.0 - smoothstep(1.345, 1.345 + soft, p.z)) *
                       smoothstep(back_of, back_of + soft, p.x) * (1.0 - smoothstep(front_of - soft, front_of, p.x)) *
                       smoothstep(0.035, 0.035 + soft, abs(p.x + 0.20)) * flank;
        // The windshield and the rear window.
        float across = 0.69 - 0.16 * clamp(from_roof / 0.42, 0.0, 1.0);
        float screen = smoothstep(0.03, 0.03 + soft, from_roof) * (1.0 - smoothstep(1.375, 1.375 + soft, p.z)) *
                       (1.0 - smoothstep(across - soft, across, side)) * step(0.22, abs(o.x)) * (1.0 - flank) *
                       step(-1.52, p.x);
        float glass = clamp(window + screen, 0.0, 1.0) * (1.0 - step(0.5, marks.x));
        base = mix(base, vec3(0.012, 0.016, 0.022), glass);
        mirror = mix(mirror, 0.16, glass);
        gloss = mix(gloss, 0.7, glass);
        tight = mix(tight, 2400.0, glass);
        // Gaps round the doors and the hood, and a dark sill.
        float doors = max(max(on_line(p.x - 0.86, 0.006), on_line(p.x + 0.20, 0.006)), on_line(p.x + 1.02, 0.006)) *
                      step(0.34, p.z) * step(p.z, 0.95) * flank;
        float handles = (1.0 - smoothstep(0.075, 0.08, min(abs(p.x - 0.02), abs(p.x + 0.84)))) *
                        (1.0 - smoothstep(0.012, 0.016, abs(p.z - 0.80))) * flank;
        float hood = on_line(p.x - 1.04, 0.006) * step(0.55, o.z) * step(side, 0.72);
        base *= 1.0 - 0.85 * max(max(doors, handles), hood);
        float dark = max(1.0 - smoothstep(0.30, 0.31, p.z), smoothstep(0.25, 0.5, -o.z));
        base = mix(base, vec3(0.018), dark);
        // Lights at both ends, and the plates.
        if (p.x > 2.0 && p.z > 0.55 && p.z < 0.70 && side > 0.40 && side < 0.72)
        {
            base = vec3(0.86, 0.88, 0.90);
            mirror = 0.25;
            glow = vec3(0.10);
        }
        if (p.x > 2.12 && p.z > 0.36 && p.z < 0.52 && side < 0.46) base = vec3(0.015);
        if (p.x < -2.08 && p.z > 0.62 && p.z < 0.80 && side > 0.44 && side < 0.76)
        {
            base = vec3(0.42, 0.012, 0.010);
            glow = vec3(0.05, 0.0, 0.0);
        }
        if (p.x < -2.1 && p.z > 0.44 && p.z < 0.56 && side < 0.24) base = vec3(0.7);
    }
    else
    {
        float r = length(p.xz);
        base = vec3(0.016, 0.016, 0.017) * (0.8 + 0.4 * noise(vec3(p.xz * 30.0, p.y * 4.0)));
        if (r < 0.69 && abs(p.y) > 0.5)
        {
            // Five spokes between a hub and a rim.
            float turn = atan(p.z, p.x) / 6.28318 * 5.0;
            float from_spoke = abs(fract(turn) - 0.5) * 2.0 * 3.14159 / 5.0 * r;
            float spoke = 1.0 - smoothstep(0.085, 0.10, from_spoke - 0.02 * r);
            float solid = max(max(spoke, smoothstep(0.58, 0.60, r)), 1.0 - smoothstep(0.17, 0.19, r));
            base = mix(vec3(0.012), vec3(0.58, 0.60, 0.62), solid);
            gloss = 0.5 * solid;
            tight = 60.0;
            mirror = 0.10 * solid;
        }
    }
    vec3 s = to_light;
    float facing = max(dot(n, s), 0.0);
    float light = dot(normalize(world_normal), s) > 0.0 || surface == 3 ? lit_part(world_place, normalize(world_normal)) : 0.0;
    vec3 sunlight = vec3(1.0, 0.94, 0.83) * 1.75;
    vec3 c = base * ((facing * (1.0 - through) + through * 0.55) * light * sunlight +
                     mix(vec3(0.20, 0.20, 0.12), vec3(0.42, 0.53, 0.72), 0.5 + 0.5 * n.z) * 0.62);
    if (gloss > 0.0)
        c += light * gloss * pow(max(dot(n, normalize(s - d)), 0.0), tight) * vec3(1.5, 1.42, 1.28);
    if (mirror > 0.0)
    {
        float glance = mix(mirror, 1.0, pow(1.0 - clamp(dot(-d, n), 0.0, 1.0), 5.0));
        glance *= surface == 1 ? 0.25 : surface == 2 ? 0.5 : 1.0;
        c = mix(c, day(reflect(d, n), s), glance);
    }
    c += glow;
    vec3 haze = day(normalize(vec3(d.xy, 0.03)), s);
    c = mix(c, haze, 1.0 - exp(-pow(away / clear_to, 1.25)));
    color = vec4(c, 1.0);
}
)glsl";
} // namespace viewer::shaders
