#include "window.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <memory>
#include <set>
#include <utility>
#include <vector>

#include "fonts.hpp"
#include "taps.hpp"
#include "world_look.hpp"

// The one file in the repository that includes GLFW and rlImGui, and with
// world_look.cpp the only one that includes raylib (the interface's files include Dear
// ImGui, which draws nothing by itself). Their include directories are SYSTEM ones
// (CMakeLists.txt), so their headers are compiled under /external:W0 and -isystem and
// the project's own warnings, errors included, stay on for this file.
#include <raylib.h>
#include <rlgl.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <imgui.h>
#include <rlImGui.h>

namespace viewer
{
namespace
{
// The full look, once it has been asked for. It lives until the window closes.
std::unique_ptr<WorldLook> world_look;
bool world_look_tried = false;
std::set<std::uint64_t> stills; // textures of make_still()
bool world_look_works = false;

Color color_of(const Rgb& c)
{
    return Color{c.r, c.g, c.b, 255};
}

// raylib 6.0 tells the display's scale only to a window it scales itself, which
// this one does not ask for: the interface does its own scaling, and the scene
// is drawn in real pixels. GLFW, which raylib is built on, knows it.
GLFWwindow* glfw_window()
{
    return glfwGetCurrentContext();
}

// raylib and rlImGui look once a frame at what is down, so the events are listened to as
// well, in front of raylib, and what it cannot have seen is told to the toolkit. Of a button
// that is where the pointer was, which by the next frame is somewhere else.
Taps key_taps;
struct Press
{
    int button{0};
    bool down{false};
    Vector2 at{};
};
std::vector<Press> presses; // since the last frame
GLFWkeyfun key_listener = nullptr;
GLFWmousebuttonfun button_listener = nullptr;

void hear_key(GLFWwindow* window, int key, int code, int action, int mods)
{
    if (key >= 0 && action != GLFW_REPEAT)
    {
        key_taps.note({key, action == GLFW_PRESS, mods});
    }
    if (key_listener != nullptr)
    {
        key_listener(window, key, code, action, mods);
    }
}

void hear_button(GLFWwindow* window, int button, int action, int mods)
{
    // raylib takes the moves of the pointer in turn, so this is where it was.
    presses.push_back({button, action == GLFW_PRESS, GetMousePosition()});
    if (button_listener != nullptr)
    {
        button_listener(window, button, action, mods);
    }
}

ImGuiKey toolkit_key(int key)
{
    const auto within = [key](int first, int last, ImGuiKey from) {
        return key >= first && key <= last ? static_cast<ImGuiKey>(from + (key - first))
                                           : ImGuiKey_None;
    };
    for (const ImGuiKey found : {within(GLFW_KEY_0, GLFW_KEY_9, ImGuiKey_0),
                                 within(GLFW_KEY_A, GLFW_KEY_Z, ImGuiKey_A),
                                 within(GLFW_KEY_F1, GLFW_KEY_F12, ImGuiKey_F1),
                                 within(GLFW_KEY_KP_0, GLFW_KEY_KP_9, ImGuiKey_Keypad0)})
    {
        if (found != ImGuiKey_None)
        {
            return found;
        }
    }
    switch (key)
    {
    case GLFW_KEY_SPACE:
        return ImGuiKey_Space;
    case GLFW_KEY_ESCAPE:
        return ImGuiKey_Escape;
    case GLFW_KEY_ENTER:
        return ImGuiKey_Enter;
    case GLFW_KEY_KP_ENTER:
        return ImGuiKey_KeypadEnter;
    case GLFW_KEY_TAB:
        return ImGuiKey_Tab;
    case GLFW_KEY_BACKSPACE:
        return ImGuiKey_Backspace;
    case GLFW_KEY_DELETE:
        return ImGuiKey_Delete;
    case GLFW_KEY_LEFT:
        return ImGuiKey_LeftArrow;
    case GLFW_KEY_RIGHT:
        return ImGuiKey_RightArrow;
    case GLFW_KEY_UP:
        return ImGuiKey_UpArrow;
    case GLFW_KEY_DOWN:
        return ImGuiKey_DownArrow;
    case GLFW_KEY_PAGE_UP:
        return ImGuiKey_PageUp;
    case GLFW_KEY_PAGE_DOWN:
        return ImGuiKey_PageDown;
    case GLFW_KEY_HOME:
        return ImGuiKey_Home;
    case GLFW_KEY_END:
        return ImGuiKey_End;
    case GLFW_KEY_LEFT_BRACKET:
        return ImGuiKey_LeftBracket;
    case GLFW_KEY_RIGHT_BRACKET:
        return ImGuiKey_RightBracket;
    case GLFW_KEY_MINUS:
        return ImGuiKey_Minus;
    case GLFW_KEY_EQUAL:
        return ImGuiKey_Equal;
    case GLFW_KEY_KP_ADD:
        return ImGuiKey_KeypadAdd;
    case GLFW_KEY_KP_SUBTRACT:
        return ImGuiKey_KeypadSubtract;
    default:
        return ImGuiKey_None; // nothing here listens to it
    }
}

// Before the frame begins: rlImGui then says where the pointer is now, and what it says of
// the buttons is known already.
void tell_presses()
{
    ImGuiIO& io = ImGui::GetIO();
    for (const Press& press : presses)
    {
        if (press.button < ImGuiMouseButton_COUNT && IsWindowFocused())
        {
            io.AddMousePosEvent(press.at.x, press.at.y);
            io.AddMouseButtonEvent(press.button, press.down);
        }
    }
    presses.clear();
}

// After the frame has begun, so that they come in the next one, behind what was typed.
void tell_taps()
{
    ImGuiIO& io = ImGui::GetIO();
    const bool listening = IsWindowFocused();
    bool told = false;
    // What is held with a key may have been let go of as well.
    const auto hold = [&io](bool control, bool shift, bool alt) {
        io.AddKeyEvent(ImGuiMod_Ctrl, control);
        io.AddKeyEvent(ImGuiMod_Shift, shift);
        io.AddKeyEvent(ImGuiMod_Alt, alt);
    };
    for (const Taps::Event& tap : key_taps.take())
    {
        const ImGuiKey key = toolkit_key(tap.key);
        if (key == ImGuiKey_None || !listening)
        {
            continue;
        }
        hold((tap.mods & GLFW_MOD_CONTROL) != 0, (tap.mods & GLFW_MOD_SHIFT) != 0,
             (tap.mods & GLFW_MOD_ALT) != 0);
        io.AddKeyEvent(key, tap.down);
        told = true;
    }
    if (told)
    {
        hold(IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL),
             IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT),
             IsKeyDown(KEY_LEFT_ALT) || IsKeyDown(KEY_RIGHT_ALT));
    }
}

// Gives the window its size in the display's own pixels, in the middle of the
// space the taskbar leaves.
void fit_to_display(const WindowOptions& options)
{
    GLFWwindow* window = glfw_window();
    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    if (window == nullptr || monitor == nullptr)
    {
        return;
    }
    const float scale = display_scale();
    int x = 0;
    int y = 0;
    int width = 0;
    int height = 0;
    glfwGetMonitorWorkarea(monitor, &x, &y, &width, &height);
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
    glfwGetWindowFrameSize(window, &left, &top, &right, &bottom);
    if (width <= 0 || height <= 0)
    {
        return;
    }
    const int w = std::clamp(static_cast<int>(std::lround(static_cast<float>(options.width) * scale)), 1,
                             std::max(width - left - right, 1));
    const int h = std::clamp(static_cast<int>(std::lround(static_cast<float>(options.height) * scale)), 1,
                             std::max(height - top - bottom, 1));
    SetWindowSize(w, h);
    SetWindowPosition(x + left + (width - left - right - w) / 2,
                      y + top + (height - top - bottom - h) / 2);
}
} // namespace

bool open_window(const std::string& title, const WindowOptions& options)
{
    // raylib logs at INFO level to stdout by default; the viewer's stdout
    // carries the report lines, so only warnings and errors are let through.
    SetTraceLogLevel(LOG_WARNING);
    unsigned int flags = 0;
    if (options.msaa)
    {
        flags |= FLAG_MSAA_4X_HINT;
    }
    if (options.vsync)
    {
        flags |= FLAG_VSYNC_HINT;
    }
    if (options.resizable)
    {
        flags |= FLAG_WINDOW_RESIZABLE;
    }
    SetConfigFlags(flags);
    InitWindow(options.width, options.height, title.c_str());
    // InitWindow returns early, leaving the window not ready, when the
    // platform layer cannot make a window or an OpenGL 3.3 context.
    if (!IsWindowReady())
    {
        return false;
    }
    SetExitKey(KEY_NULL); // Esc belongs to the interface (docs/11, section 9)
    if (options.fit_display)
    {
        fit_to_display(options);
    }
    return true;
}

void close_window()
{
    for (const std::uint64_t still : std::exchange(stills, {}))
    {
        rlUnloadTexture(static_cast<unsigned int>(still));
    }
    world_look.reset(); // while there is an OpenGL context to free it in
    world_look_tried = false;
    world_look_works = false;
    CloseWindow();
}

void set_window_title(const std::string& title)
{
    SetWindowTitle(title.c_str());
}

bool close_requested()
{
    return WindowShouldClose();
}

double wall_seconds()
{
    return GetTime();
}

int render_width()
{
    return GetRenderWidth();
}

int render_height()
{
    return GetRenderHeight();
}

float display_scale()
{
    float x = 1.0F;
    float y = 1.0F;
    if (GLFWwindow* window = glfw_window())
    {
        glfwGetWindowContentScale(window, &x, &y);
    }
    return std::isfinite(x) && x > 0.0F ? x : 1.0F;
}

void* window_handle()
{
    return GetWindowHandle();
}

std::string program_directory()
{
    return GetApplicationDirectory();
}

std::vector<std::string> take_dropped_files()
{
    std::vector<std::string> paths;
    if (IsFileDropped())
    {
        const FilePathList files = LoadDroppedFiles();
        for (unsigned int i = 0; i < files.count; ++i)
        {
            paths.emplace_back(files.paths[i]);
        }
        UnloadDroppedFiles(files);
    }
    return paths;
}

void start_interface()
{
    // rlImGuiSetup() would add the toolkit's own font.
    rlImGuiBeginInitImGui();
    add_fonts();
    rlImGuiEndInitImGui();
    if (GLFWwindow* window = glfw_window())
    {
        key_listener = glfwSetKeyCallback(window, hear_key);
        button_listener = glfwSetMouseButtonCallback(window, hear_button);
    }
}

void stop_interface()
{
    if (GLFWwindow* window = glfw_window(); window != nullptr && key_listener != nullptr)
    {
        glfwSetKeyCallback(window, key_listener);
        glfwSetMouseButtonCallback(window, button_listener);
        key_listener = nullptr;
        button_listener = nullptr;
    }
    rlImGuiShutdown();
}

void begin_interface()
{
    // The smallest window follows the scale of the display it is moved to.
    static float limited_at = 0.0F;
    const float scale = display_scale();
    if (scale != limited_at)
    {
        limited_at = scale;
        SetWindowMinSize(static_cast<int>(480.0F * scale), static_cast<int>(360.0F * scale));
    }

    // While the window is in the background rlImGui reports the pointer at its
    // top left corner, where it would light up whatever is there.
    ImGuiIO& io = ImGui::GetIO();
    if (IsWindowFocused())
    {
        io.ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
    }
    else
    {
        io.ConfigFlags |= ImGuiConfigFlags_NoMouse;
    }
    tell_presses();
    rlImGuiBegin();
    tell_taps();
}

bool can_draw_world(Place place)
{
    if (!world_look_tried)
    {
        world_look_tried = true;
        world_look = std::make_unique<WorldLook>();
        world_look_works = world_look->start();
        if (!world_look_works)
        {
            world_look.reset();
            std::cerr << "malloy_viewer: this computer cannot draw the full look, so the "
                         "simple picture is used\n";
        }
    }
    return world_look_works && world_look->can_draw(place);
}

namespace
{
// The simple picture: flat-shaded triangles and lines, straight into the window.
void draw_list(const CameraSetup& setup, const DrawList& list, const Viewport& viewport)
{
    // raylib's perspective takes its clip planes from rlgl's cull distances,
    // which default to fixed constants; the render model's planes replace them
    // every frame, before BeginMode3D builds the projection.
    rlSetClipPlanes(setup.near_plane, setup.far_plane);
    Camera3D camera{};
    camera.position = Vector3{setup.position[0], setup.position[1], setup.position[2]};
    camera.target = Vector3{0.0F, 0.0F, 0.0F};
    camera.up = Vector3{setup.up[0], setup.up[1], setup.up[2]};
    camera.fovy = static_cast<float>(setup.fovy_degrees);
    camera.projection = CAMERA_PERSPECTIVE;
    BeginMode3D(camera);

    // BeginMode3D takes the shape of the picture from the whole window. The
    // scene has only its viewport, whose rows OpenGL counts from the bottom.
    const int width = std::max(viewport.width, 1);
    const int height = std::max(viewport.height, 1);
    rlViewport(viewport.x, GetRenderHeight() - viewport.y - height, width, height);
    const double top = setup.near_plane * std::tan(setup.fovy_degrees * 0.5 * DEG2RAD);
    const double right = top * width / height;
    rlMatrixMode(RL_PROJECTION);
    rlLoadIdentity();
    rlFrustum(-right, right, -top * (1.0 + setup.lift), top * (1.0 - setup.lift), setup.near_plane,
              setup.far_plane);
    rlMatrixMode(RL_MODELVIEW);

    // One batch per primitive kind: rlVertex3f flushes the batch itself when
    // it fills, at a whole triangle or line.
    const std::size_t triangle_count = list.triangle_colors.size();
    if (triangle_count > 0)
    {
        rlBegin(RL_TRIANGLES);
        for (std::size_t i = 0; i < triangle_count; ++i)
        {
            const Rgb& c = list.triangle_colors[i];
            rlColor4ub(c.r, c.g, c.b, 255);
            const float* v = &list.triangles[9 * i];
            rlVertex3f(v[0], v[1], v[2]);
            rlVertex3f(v[3], v[4], v[5]);
            rlVertex3f(v[6], v[7], v[8]);
        }
        rlEnd();
    }
    const std::size_t line_count = list.line_colors.size();
    if (line_count > 0)
    {
        rlBegin(RL_LINES);
        for (std::size_t i = 0; i < line_count; ++i)
        {
            const Rgb& c = list.line_colors[i];
            rlColor4ub(c.r, c.g, c.b, 255);
            const float* v = &list.lines[6 * i];
            rlVertex3f(v[0], v[1], v[2]);
            rlVertex3f(v[3], v[4], v[5]);
        }
        rlEnd();
    }
    EndMode3D(); // draws the batch, so the viewport can go back
    rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());

}
} // namespace

namespace
{
// Over a fresh ground, in the look that was asked for.
void draw_scene(const Shot& shot, const Viewport& viewport, Rgb background)
{
    BeginDrawing();
    ClearBackground(color_of(background));
    if (shot.world == nullptr || !can_draw_world(shot.world->place))
    {
        draw_list(shot.camera, shot.list, viewport);
    }
    else if (!world_look->draw(*shot.world, viewport, shot.resolution))
    {
        world_look_works = false; // the next picture is the simple one
        std::cerr << "malloy_viewer: the full look could not be drawn at this size, so the "
                     "simple picture is used\n";
    }
}
} // namespace

std::uint64_t make_still(const Shot& shot, int width, int height, Rgb background)
{
    if (width < 1 || height < 1 || width > GetRenderWidth() || height > GetRenderHeight())
    {
        return 0;
    }
    // In the corner that OpenGL counts from, which is the lower left one.
    draw_scene(shot, Viewport{0, GetRenderHeight() - height, width, height}, background);
    rlDrawRenderBatchActive();
    unsigned char* const pixels = rlReadScreenPixels(width, height);
    if (pixels == nullptr)
    {
        return 0;
    }
    const unsigned int texture =
        rlLoadTexture(pixels, width, height, RL_PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, 1);
    MemFree(pixels);
    if (texture != 0)
    {
        rlTextureParameters(texture, RL_TEXTURE_MIN_FILTER, RL_TEXTURE_FILTER_LINEAR);
        rlTextureParameters(texture, RL_TEXTURE_MAG_FILTER, RL_TEXTURE_FILTER_LINEAR);
        rlTextureParameters(texture, RL_TEXTURE_WRAP_S, RL_TEXTURE_WRAP_CLAMP);
        rlTextureParameters(texture, RL_TEXTURE_WRAP_T, RL_TEXTURE_WRAP_CLAMP);
        stills.insert(texture);
    }
    return texture;
}

void drop_still(std::uint64_t still)
{
    if (stills.erase(still) > 0)
    {
        rlUnloadTexture(static_cast<unsigned int>(still));
    }
}

double present(const Shot& shot, const Viewport& viewport, Rgb background, bool interface_too,
               std::vector<std::uint8_t>* pixels)
{
    const double start = GetTime();
    draw_scene(shot, viewport, background);

    if (interface_too)
    {
        rlImGuiEnd();
        // A letter on the map of the nodes does not stand on whole pixels. Without this some of
        // its rows are left out. Where one does, nothing is different.
        for (const ImTextureData* const letters : ImGui::GetPlatformIO().Textures)
        {
            if (letters->Status == ImTextureStatus_OK && letters->BackendUserData != nullptr)
            {
                SetTextureFilter(*static_cast<const Texture*>(letters->BackendUserData),
                                 TEXTURE_FILTER_BILINEAR);
            }
        }
    }

    if (pixels != nullptr)
    {
        // Everything queued so far is drawn first, then the back buffer is read
        // before EndDrawing swaps it away.
        rlDrawRenderBatchActive();
        Image image = LoadImageFromScreen();
        const std::size_t bytes = static_cast<std::size_t>(image.width) *
                                  static_cast<std::size_t>(image.height) * 4U;
        pixels->resize(bytes);
        if (image.data != nullptr && bytes > 0)
        {
            std::memcpy(pixels->data(), image.data, bytes);
        }
        UnloadImage(image);
    }
    EndDrawing();
    return GetTime() - start;
}
} // namespace viewer
