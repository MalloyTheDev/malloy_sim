#include "self_test.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "palette.hpp"

namespace viewer
{
namespace view3d = malloy::view3d;
using view3d::Real;
using view3d::Vec3;

namespace
{
// What the checks know of one subject: its bounding sphere, and the radius of
// a sphere it certainly covers (for a box, its smallest half-width).
struct Subject
{
    Vec3 center;
    Real outer{0};
    Real inner{0};
};

std::vector<Subject> subjects_of(const view3d::Frame& frame, const Look& look)
{
    std::vector<Subject> out;
    for (const view3d::Sphere& s : frame.spheres)
    {
        out.push_back(Subject{s.center, s.radius, s.radius});
    }
    for (const view3d::Box& b : frame.boxes)
    {
        const Vec3& h = b.half_extents;
        out.push_back(Subject{b.center, malloy::math::length(h), std::min({h.x, h.y, h.z})});
    }
    for (const view3d::Tube& t : frame.tubes)
    {
        const Real half = malloy::math::distance(t.a, t.b) * 0.5;
        if (view3d::is_subject(t.role))
        {
            const Real wide = std::max(t.radius, t.end_radius);
            out.push_back(Subject{(t.a + t.b) * 0.5, std::hypot(half, wide),
                                  std::min({half, t.radius, t.end_radius})});
        }
    }
    for (const view3d::Point& p : frame.points)
    {
        const Real r = point_radius(look, p);
        if (r > 0)
        {
            out.push_back(Subject{p.position, r, r});
        }
    }
    return out;
}

bool is_background(const std::vector<std::uint8_t>& rgba, int width, int x, int y, Rgb bg)
{
    const std::size_t i = 4U * (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                                static_cast<std::size_t>(x));
    return rgba[i] == bg.r && rgba[i + 1] == bg.g && rgba[i + 2] == bg.b;
}
} // namespace

PixelReport check_pixels(const std::vector<std::uint8_t>& rgba, int width, int height,
                         Rgb background, const view3d::Frame& frame, const Look& look)
{
    PixelReport report;
    std::ostringstream why;
    if (width <= 0 || height <= 0 ||
        rgba.size() != 4U * static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
    {
        report.failure = "no pixels were read back";
        return report;
    }

    // (a) Not blank.
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            report.drawn_pixels += is_background(rgba, width, x, y, background) ? 0U : 1U;
        }
    }
    if (report.drawn_pixels == 0)
    {
        report.failure = "the picture is blank";
        return report;
    }

    const view3d::Camera& cam = look.camera;
    const Real t = std::tan(cam.fovy * 0.5);
    const Real pixels_per_unit = 0.5 * look.viewport_height / t; // at depth 1
    const std::vector<Subject> subjects = subjects_of(frame, look);

    // (b) Every subject at least 2 px across is drawn where the model puts it.
    for (const Subject& s : subjects)
    {
        const Vec3 ndc = view3d::project(cam, look.aspect, s.center);
        if (!(ndc.z > 0))
        {
            continue;
        }
        if (s.inner / ndc.z * pixels_per_unit < 1.0)
        {
            continue; // under 2 px across: too small to probe
        }
        const Real px = (ndc.x + 1.0) * 0.5 * width;
        const Real py = (1.0 - ndc.y) * 0.5 * height;
        const int x = static_cast<int>(std::floor(px));
        const int y = static_cast<int>(std::floor(py));
        ++report.subject_probes;
        if (x < 0 || y < 0 || x >= width || y >= height)
        {
            why << "a subject projects off screen at (" << px << ", " << py << ")";
            report.failure = why.str();
            return report;
        }
        if (is_background(rgba, width, x, y, background))
        {
            why << "the subject at pixel (" << x << ", " << y << ") is not drawn there";
            report.failure = why.str();
            return report;
        }
    }

    // (c) Clear pixels are background. A pixel is clear of a subject when its
    // view ray misses the subject's bounding sphere by an angle of more than
    // 3 px + 0.1 of the sphere's radius, measured at the centre of the view
    // (where a pixel subtends the largest angle, so the margin only grows
    // toward the edges). The ray is built in the model's own camera convention
    // (view3d::project's: looking down -z, x right, y up), which the drawing
    // must agree with for the check to pass.
    const Vec3 f = malloy::math::normalize(cam.target - cam.position);
    const Vec3 side = malloy::math::normalize(malloy::math::cross(f, cam.up));
    const Vec3 u = malloy::math::cross(side, f);
    const Real pixel_angle = 2.0 * t / look.viewport_height;
    for (int y = 8; y < height; y += 16)
    {
        for (int x = 8; x < width; x += 16)
        {
            const Real nx = (2.0 * (x + 0.5) / width) - 1.0;
            const Real ny = 1.0 - (2.0 * (y + 0.5) / height);
            const Vec3 ray = malloy::math::normalize(f + side * (nx * look.aspect * t) + u * (ny * t));
            bool clear = true;
            for (const Subject& s : subjects)
            {
                const Vec3 to = s.center - cam.position;
                const Real d = malloy::math::length(to);
                if (!(d > s.outer))
                {
                    clear = false; // the eye is inside it
                    break;
                }
                const Real cosine = std::clamp(malloy::math::dot(ray, to) / d, -1.0, 1.0);
                const Real angle = std::acos(cosine);
                const Real radius = std::asin(s.outer / d);
                const Real radius_pixels = radius / pixel_angle;
                if (angle <= radius + (3.0 + 0.1 * radius_pixels) * pixel_angle)
                {
                    clear = false;
                    break;
                }
            }
            if (!clear)
            {
                continue;
            }
            ++report.clear_probes;
            if (!is_background(rgba, width, x, y, background))
            {
                why << "pixel (" << x << ", " << y
                    << ") is drawn where the model has nothing";
                report.failure = why.str();
                return report;
            }
        }
    }
    return report;
}

std::string check_subjects(const std::vector<std::uint8_t>& with,
                           const std::vector<std::uint8_t>& without, int width, int height,
                           const view3d::Frame& frame, const Look& look)
{
    if (width <= 0 || height <= 0 || with.size() != without.size() ||
        with.size() != 4U * static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
    {
        return "no pixels were read back";
    }
    constexpr int step = 8; // of a color out of 255: more than the grain of the picture
    const auto differs = [&](int x, int y) {
        const std::size_t i =
            4U * (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                  static_cast<std::size_t>(x));
        int most = 0;
        for (std::size_t k = 0; k < 3; ++k)
        {
            most = std::max(most, std::abs(static_cast<int>(with[i + k]) -
                                           static_cast<int>(without[i + k])));
        }
        return most > step;
    };
    const Real pixels_per_unit = 0.5 * look.viewport_height / std::tan(look.camera.fovy * 0.5);
    std::size_t probed = 0;
    for (const Subject& s : subjects_of(frame, look))
    {
        const Vec3 ndc = view3d::project(look.camera, look.aspect, s.center);
        const Real radius = ndc.z > 0 ? s.inner / ndc.z * pixels_per_unit : Real{0};
        if (radius < 3.0)
        {
            continue;
        }
        ++probed;
        const Real px = (ndc.x + 1.0) * 0.5 * width;
        const Real py = (1.0 - ndc.y) * 0.5 * height;
        // One side of a world is night, so the whole of the disc is looked at.
        bool seen = false;
        for (int j = -4; j <= 4 && !seen; ++j)
        {
            for (int i = -4; i <= 4 && !seen; ++i)
            {
                const int x = static_cast<int>(std::floor(px + 0.17 * i * radius));
                const int y = static_cast<int>(std::floor(py + 0.17 * j * radius));
                seen = i * i + j * j <= 25 && x >= 0 && y >= 0 && x < width && y < height &&
                       differs(x, y);
            }
        }
        if (!seen)
        {
            std::ostringstream why;
            why << "the subject at pixel (" << px << ", " << py << ") is not drawn there";
            return why.str();
        }
    }
    return probed > 0 ? std::string{} : std::string{"no subject is large enough to check"};
}

namespace
{
// The same color but for how a graphics driver rounds a mixed one.
bool is_near(const std::vector<std::uint8_t>& rgba, int width, int x, int y, Rgb c)
{
    const std::size_t i = 4U * (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                                static_cast<std::size_t>(x));
    const auto near = [](int a, int b) { return std::abs(a - b) <= 1; };
    return near(rgba[i], c.r) && near(rgba[i + 1], c.g) && near(rgba[i + 2], c.b);
}

// The color of a ground that covers another by this much.
Rgb over(const Rgb& ground, const Rgb& behind, float cover)
{
    const auto mixed = [cover](std::uint8_t a, std::uint8_t b) {
        return static_cast<std::uint8_t>(
            std::lround(static_cast<float>(a) * cover + static_cast<float>(b) * (1.0F - cover)));
    };
    return Rgb{mixed(ground.r, behind.r), mixed(ground.g, behind.g), mixed(ground.b, behind.b)};
}

double brightness(const std::vector<std::uint8_t>& rgba, int width, int x, int y)
{
    const std::size_t i = 4U * (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                                static_cast<std::size_t>(x));
    return palette::luminance(Rgb{rgba[i], rgba[i + 1], rgba[i + 2]});
}
} // namespace

std::string check_panels(const std::vector<std::uint8_t>& rgba, int width, int height,
                         const Layout& layout)
{
    if (width <= 0 || height <= 0 ||
        rgba.size() != 4U * static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
    {
        return "no pixels were read back";
    }
    // A drawer lets a little through of what is behind it, which is one color here.
    const Rgb through = over(palette::panel, background_color, palette::panel_cover);
    struct Panel
    {
        const char* name;
        Rect rect;
        Rgb ground;
    };
    // Of the bar, the part under its timeline.
    const float line = layout.timeline.y + layout.timeline.h - layout.bar.y;
    const Panel panels[]{
        {"bar", Rect{layout.bar.x, layout.bar.y + line, layout.bar.w, layout.bar.h - line},
         palette::panel},
        {"right drawer", layout.right, through}};
    for (const Panel& p : panels)
    {
        const int x0 = static_cast<int>(p.rect.x) + 2;
        const int y0 = static_cast<int>(p.rect.y) + 2;
        const int x1 = static_cast<int>(p.rect.x + p.rect.w) - 3;
        const int y1 = static_cast<int>(p.rect.y + p.rect.h) - 3;
        if (p.rect.empty() || x0 < 0 || y0 < 0 || x1 >= width || y1 >= height || x1 <= x0 ||
            y1 <= y0)
        {
            return std::string{"the "} + p.name + " has no place in the window";
        }
        for (const auto& [x, y] : {std::pair{x0, y0}, std::pair{x1, y0}, std::pair{x0, y1}})
        {
            if (!is_near(rgba, width, x, y, p.ground))
            {
                return std::string{"the "} + p.name + " does not show its background at pixel (" +
                       std::to_string(x) + ", " + std::to_string(y) + ")";
            }
        }
        std::size_t drawn = 0;
        for (int y = y0; y <= y1; ++y)
        {
            for (int x = x0; x <= x1; ++x)
            {
                drawn += is_near(rgba, width, x, y, p.ground) ? 0U : 1U;
            }
        }
        if (drawn < 50)
        {
            return std::string{"the "} + p.name + " is empty";
        }
    }
    std::size_t scene = 0;
    for (int y = static_cast<int>(layout.view.y) + 1;
         y < static_cast<int>(layout.view.y + layout.view.h) - 1; ++y)
    {
        for (int x = static_cast<int>(layout.view.x) + 1;
             x < static_cast<int>(layout.view.x + layout.view.w) - 1; ++x)
        {
            scene += is_background(rgba, width, x, y, background_color) ? 1U : 0U;
        }
    }
    return scene > 0 ? std::string{} : std::string{"a panel covers the 3D view"};
}

std::string check_outline(const std::vector<std::uint8_t>& plain,
                          const std::vector<std::uint8_t>& marked, int width, int height,
                          const Rect& view, const view3d::Outline& outline)
{
    if (plain.size() != marked.size() || marked.empty() || outline.points.size() < 2)
    {
        return "there is no outline to check";
    }
    // A light pixel within two pixels of the point, and a dark one within four.
    const auto has_mark = [&](const std::vector<std::uint8_t>& rgba, double px, double py) {
        double lightest = 0.0;
        double darkest = 1.0;
        for (int dy = -4; dy <= 4; ++dy)
        {
            for (int dx = -4; dx <= 4; ++dx)
            {
                const int x = static_cast<int>(std::floor(px)) + dx;
                const int y = static_cast<int>(std::floor(py)) + dy;
                if (x < 0 || y < 0 || x >= width || y >= height || dx * dx + dy * dy > 16)
                {
                    continue;
                }
                const double b = brightness(rgba, width, x, y);
                darkest = std::min(darkest, b);
                if (dx * dx + dy * dy <= 4)
                {
                    lightest = std::max(lightest, b);
                }
            }
        }
        return lightest > 0.7 && darkest < 0.02;
    };
    std::size_t probes = 0;
    std::size_t with = 0;
    std::size_t without = 0;
    const std::size_t n = outline.points.size();
    for (std::size_t i = 0; i + (outline.closed ? 0U : 1U) < n; ++i)
    {
        const auto& a = outline.points[i];
        const auto& b = outline.points[(i + 1) % n];
        for (const double t : {0.25, 0.5, 0.75})
        {
            const double nx = a.x + (b.x - a.x) * t;
            const double ny = a.y + (b.y - a.y) * t;
            if (std::abs(nx) > 0.9 || std::abs(ny) > 0.7)
            {
                continue; // under the view's own controls, or outside it
            }
            const double px = view.x + (nx + 1.0) * 0.5 * view.w;
            const double py = view.y + (1.0 - ny) * 0.5 * view.h;
            ++probes;
            with += has_mark(marked, px, py) ? 1U : 0U;
            without += has_mark(plain, px, py) ? 1U : 0U;
        }
    }
    std::ostringstream why;
    if (probes == 0)
    {
        return "the outline is nowhere in the middle of the view";
    }
    if (10 * with < 9 * probes || 10 * without > 2 * probes)
    {
        why << "the outline is on " << with << " of " << probes << " probes, and on " << without
            << " with nothing selected";
    }
    return why.str();
}
} // namespace viewer
