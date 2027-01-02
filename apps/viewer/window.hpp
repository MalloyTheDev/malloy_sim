#pragma once

#include <cstdint>
#include <string>
#include <vector>

// The window: the only part of the viewer that talks to raylib (window.cpp, and
// world_look.cpp, which it alone uses, are the files that include raylib's
// headers). Everything here is plain
// data, so the rest of the viewer, and the render model behind it, never sees a
// graphics type. Geometry arrives already final, in float, relative to the
// camera target; this layer draws it and computes nothing. The keyboard and the
// mouse go to the interface (gui.hpp), which says what they mean.
namespace viewer
{
struct Rgb
{
    std::uint8_t r{0};
    std::uint8_t g{0};
    std::uint8_t b{0};
};

// One frame's worth of flat-shaded triangles and coloured lines, positions
// relative to the camera target (so float keeps its precision far from the
// world origin).
struct DrawList
{
    std::vector<float> triangles; // 9 floats per triangle, counter-clockwise from its front
    std::vector<Rgb> triangle_colors;
    std::vector<float> lines; // 6 floats per line
    std::vector<Rgb> line_colors;

    void clear()
    {
        triangles.clear();
        triangle_colors.clear();
        lines.clear();
        line_colors.clear();
    }
};

// The drawing camera, relative to its target, which is therefore the origin.
// fovy is in DEGREES here, which is what raylib takes; the render model's
// camera is in radians.
struct CameraSetup
{
    float position[3]{0.0F, -3.0F, 0.0F};
    float up[3]{0.0F, 0.0F, 1.0F};
    double fovy_degrees{45.0};
    double near_plane{0.01};
    double far_plane{100.0};
    double lift{0.0}; // how much higher everything is shown, in halves of the height
};

struct WindowOptions
{
    int width{1280}; // logical pixels
    int height{720};
    bool msaa{true};
    bool vsync{true};
    bool resizable{true};
    // Scale the size by the display's own scale and keep it inside the part of
    // the display that windows may use. Off, the size is exact.
    bool fit_display{true};
};

// Opens the window and its OpenGL context. False when no context can be made
// (no display, or no OpenGL 3.3 driver); nothing else is then valid to call.
bool open_window(const std::string& title, const WindowOptions& options);
void close_window();
void set_window_title(const std::string& title);

// The close button, or the system asking the program to end.
bool close_requested();

// Seconds since the window opened, from the platform's monotonic clock.
double wall_seconds();

// The framebuffer size, which is also the window's size in the pixels the
// mouse moves in.
int render_width();
int render_height();

// Window pixels per logical pixel on the display the window is on: 1.5 at 150
// percent. It changes when the window moves to another display.
float display_scale();

// The platform's window handle, for a system dialog.
void* window_handle();

// The folder the program is in, with a separator at the end, whatever the
// working directory is. UTF-8.
std::string program_directory();

// Files dropped on the window since the last call, as UTF-8 paths.
std::vector<std::string> take_dropped_files();

// The interface: start_interface() once after open_window(), then
// begin_interface() before the interface's own calls in every frame.
// present() draws what they made.
void start_interface();
void stop_interface();
void begin_interface();

// The part of the window a picture goes in, in window pixels from the top left.
struct Viewport
{
    int x{0};
    int y{0};
    int width{0};
    int height{0};
};

struct WorldPicture; // world_picture.hpp

// Whether this computer can draw the full look. The first call makes what that
// needs, and says on stderr why not when it cannot. False from then on if a
// picture ever fails.
enum class Place; // world_picture.hpp
bool can_draw_world(Place place);

// What there is to draw of the scene: the full look when `world` is given, and
// otherwise the list.
struct Shot
{
    const CameraSetup& camera;
    const DrawList& list;
    const WorldPicture* world{nullptr};
    float resolution{1.0F}; // of the full look, against the size it is shown at
};

// A picture for the interface to show, by the number that this returns: the scene alone, drawn
// in a corner of the window before the frame is, which covers it again. 0 when there is no
// room or no memory for it. close_window() drops those that are left.
std::uint64_t make_still(const Shot& shot, int width, int height, Rgb background);
void drop_still(std::uint64_t still); // and nothing for 0

// Draws one frame and presents it: the scene in `viewport`, and the interface
// over it when asked. When `pixels` is given, the back buffer is read into it
// first (RGBA, top row first, render_width x render_height), so what is read is
// exactly what is about to be shown. Returns the seconds it took, the wait for
// the display included.
double present(const Shot& shot, const Viewport& viewport, Rgb background, bool interface_too,
               std::vector<std::uint8_t>* pixels);
} // namespace viewer
