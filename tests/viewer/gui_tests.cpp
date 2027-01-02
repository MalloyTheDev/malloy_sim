// The viewer's interface, used from end to end (issue #81): the program's own
// loop, its session, drawers and dialogs run over a window that is not there. A
// script presses keys and moves the mouse, one thing a frame, and reads the
// text they drew. Nothing here needs a display or OpenGL.
//
// The program calls begin_interface() once a frame; that is where a script
// goes on. A script is a coroutine, so that a test reads from top to bottom.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <coroutine>
#include <cstdint>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>
#include <imgui_node_editor.h>

#include <malloy/math/vec3.hpp>
#include <malloy/nodes/change.hpp>
#include <malloy/nodes/share.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scene/starts.hpp>

#include "file_dialog.hpp"
#include "fonts.hpp"
#include "gallery.hpp"
#include "gui.hpp"
#include "gui_widgets.hpp"
#include "playback.hpp"
#include "program.hpp"
#include "window.hpp"

namespace
{
namespace fs = std::filesystem;
using malloy::scene::Id;
using malloy::scene::no_id;
using malloy::scenario::EntityKind;

const std::string scenario_dir = MALLOY_SCENARIO_DIR;

// --- the script ---

class Script
{
public:
    struct promise_type
    {
        Script get_return_object()
        {
            return Script{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }
        void return_void() {}
        void unhandled_exception() { std::terminate(); }
    };
    explicit Script(std::coroutine_handle<promise_type> handle) : handle_{handle} {}
    Script(Script&& other) noexcept : handle_{std::exchange(other.handle_, {})} {}
    Script(const Script&) = delete;
    Script& operator=(const Script&) = delete;
    Script& operator=(Script&&) = delete;
    ~Script()
    {
        if (handle_)
        {
            handle_.destroy();
        }
    }
    bool done() const { return !handle_ || handle_.done(); }
    void resume() { handle_.resume(); }

private:
    std::coroutine_handle<promise_type> handle_;
};

// --- the window that is not there ---

struct Item
{
    ImRect rect;
    std::string label;
};

struct FakeWindow
{
    float width{1280.0F};
    float height{720.0F};
    float scale{1.0F};
    Script* script{nullptr};
    viewer::Program* program{nullptr};
    std::deque<std::function<void()>> input; // one a frame
    int rest{0};                             // frames to let pass before the script goes on
    std::vector<Item> items;                 // of the last frame, in the order they were made
    std::vector<std::pair<ImGuiID, ImRect>> rects;
    std::string text; // what the last frame wrote
    std::string title;
    std::vector<std::string> dropped;
    viewer::CameraSetup camera;
    std::array<float, 3> drawn{}; // a corner of the scene, from what the camera looks at
    std::size_t amber{0};   // corners in that color, of what the interface drew over the world
    std::size_t corners{0}; // of everything that was drawn in the simple look
    viewer::Viewport viewport;
    viewer::FileDialogResult dialog{viewer::FileDialogResult::Unavailable};
    std::string dialog_path;
    std::string suggested; // the name that a dialog for saving began with
    int dialogs{0};
    bool full_look{false}; // whether this computer could draw it
    std::optional<viewer::WorldPicture> world; // the last one, when it was asked for
    float resolution{0.0F};
    std::set<std::uint64_t> stills; // that are there
    std::uint64_t last_still{0};
    std::set<std::uint64_t> dropped_now; // in this frame, which may show none of them
    int stale{0}; // pictures that were shown after they had been dropped
    int still_worlds{0}; // how many of them were in the full look
    double picture_seconds{0.0}; // that drawing a picture takes
    bool failed{false};
};
FakeWindow fake;

// Where a failure is reported while the program's own output is caught.
std::ostream& report()
{
    static std::ostream stream{std::cerr.rdbuf()};
    return stream;
}

// Lets the input that is queued happen, and then two frames for its effect.
struct Settle
{
    bool await_ready() const noexcept { return false; }
    void await_suspend(std::coroutine_handle<>) const noexcept { fake.rest = 3; }
    void await_resume() const noexcept {}
};
Settle settle()
{
    return {};
}
Settle frames(int n)
{
    for (int i = 0; i < n; ++i)
    {
        fake.input.emplace_back([] {});
    }
    return {};
}

void key(ImGuiKeyChord chord)
{
    const auto send = [chord](bool down) {
        ImGuiIO& io = ImGui::GetIO();
        for (const ImGuiKey mod : {ImGuiMod_Ctrl, ImGuiMod_Shift, ImGuiMod_Alt})
        {
            if ((chord & mod) != 0)
            {
                io.AddKeyEvent(mod, down);
            }
        }
        io.AddKeyEvent(static_cast<ImGuiKey>(chord & ~ImGuiMod_Mask_), down);
    };
    fake.input.emplace_back([send] { send(true); });
    fake.input.emplace_back([send] { send(false); });
}

void type(const std::string& text)
{
    for (const char c : text)
    {
        fake.input.emplace_back([c] { ImGui::GetIO().AddInputCharacter(static_cast<unsigned>(c)); });
    }
}

void mouse_to(float x, float y)
{
    fake.input.emplace_back([x, y] { ImGui::GetIO().AddMousePosEvent(x, y); });
}

void mouse(ImGuiMouseButton button, bool down)
{
    fake.input.emplace_back([=] { ImGui::GetIO().AddMouseButtonEvent(button, down); });
}

void click_at(float x, float y)
{
    mouse_to(x, y);
    mouse(ImGuiMouseButton_Left, true);
    mouse(ImGuiMouseButton_Left, false);
}

// The control with this label; the topmost when a dialog has one of its own.
std::optional<ImRect> find(const std::string& label)
{
    for (auto item = fake.items.rbegin(); item != fake.items.rend(); ++item)
    {
        if (item->label == label)
        {
            return item->rect;
        }
    }
    return std::nullopt;
}

std::vector<ImRect> all_of(const std::string& label)
{
    std::vector<ImRect> rects;
    for (const auto& item : fake.items)
    {
        if (item.label == label)
        {
            rects.push_back(item.rect);
        }
    }
    return rects;
}

bool click(const std::string& label)
{
    const std::optional<ImRect> rect = find(label);
    if (!rect)
    {
        report() << "there is no control called '" << label << "'\n";
        fake.failed = true;
        return false;
    }
    click_at(rect->GetCenter().x, rect->GetCenter().y);
    return true;
}

bool shows(const std::string& text)
{
    return fake.text.find(text) != std::string::npos;
}

// The step the bar shows under the time: "step 6,611", and not "at step 6,611", which
// other places say of their numbers.
std::uint64_t shown_step()
{
    const std::string& s = fake.text;
    for (std::size_t at = s.rfind("step "); at != std::string::npos && at > 0;
         at = s.rfind("step ", at - 1))
    {
        const char first = at + 5 < s.size() ? s[at + 5] : ' ';
        if ((s[at - 1] != '\n' && s[at - 1] != ' ') || first < '0' || first > '9' ||
            (at >= 3 && (s.compare(at - 3, 3, "At ") == 0 || s.compare(at - 3, 3, "at ") == 0 ||
                         s.compare(at - 3, 3, "to ") == 0)))
        {
            continue;
        }
        std::uint64_t step = 0;
        for (std::size_t i = at + 5; i < s.size() && (s[i] == ',' || (s[i] >= '0' && s[i] <= '9'));
             ++i)
        {
            step = s[i] == ',' ? step : 10 * step + static_cast<std::uint64_t>(s[i] - '0');
        }
        return step;
    }
    return ~std::uint64_t{0};
}

// The one button of the bar that plays and pauses says which it would do.
bool playing()
{
    return find("Pause").has_value();
}

const char* const at_the_end = "The end of this scene. Play goes on from here.";

viewer::Interface& ui()
{
    return fake.program->gui;
}

// What a thing of a scene is called by: the same each time that scene is opened.
Id thing(const std::string& file, EntityKind kind, std::size_t index)
{
    const malloy::scenario::LoadResult loaded =
        malloy::scenario::load_scenario_file(scenario_dir + "/" + file);
    const viewer::Playback::Begun begun =
        viewer::Playback::begin(loaded.scenario, std::nullopt, 0.0);
    return begun.run->worlds().at({kind, index});
}

double eye_distance()
{
    const float* p = fake.camera.position;
    return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
}

// The label of the control the keyboard is on.
std::string focused()
{
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    if (!g.IO.NavVisible)
    {
        return "(nothing)";
    }
    for (std::size_t i = 0; i < fake.rects.size(); ++i)
    {
        if (fake.rects[i].first == g.NavId)
        {
            // The innermost: a part of the window can begin where its first control does.
            for (auto at = fake.items.rbegin(); at != fake.items.rend(); ++at)
            {
                const Item& item = *at;
                if (item.rect.Min.x == fake.rects[i].second.Min.x &&
                    item.rect.Min.y == fake.rects[i].second.Min.y)
                {
                    return item.label;
                }
            }
        }
    }
    return "(unlabelled)";
}

#define EXPECT(expression)                                                              \
    do                                                                                  \
    {                                                                                   \
        if (!(expression))                                                              \
        {                                                                               \
            report() << "EXPECT failed: " #expression " at " << __FILE__ << ":"        \
                      << __LINE__ << "\n--- the last frame said:\n"                     \
                      << fake.text << "\n--- focus: " << focused() << '\n';             \
            fake.failed = true;                                                         \
            co_return;                                                                  \
        }                                                                               \
    } while (false)
} // namespace

// What the toolkit tells a test about every control, when it is built with its
// hooks on.
void ImGuiTestEngineHook_ItemAdd(ImGuiContext*, ImGuiID id, const ImRect& rect,
                                 const ImGuiLastItemData*)
{
    namespace ed = ax::NodeEditor;
    if (ed::GetCurrentEditor() != nullptr && !ed::IsSuspended())
    {
        // On the map of the nodes, which has places and a size of its own.
        fake.rects.emplace_back(id, ImRect{ed::CanvasToScreen(rect.Min), ed::CanvasToScreen(rect.Max)});
        return;
    }
    fake.rects.emplace_back(id, rect);
}

void ImGuiTestEngineHook_ItemInfo(ImGuiContext*, ImGuiID id, const char* label,
                                  ImGuiItemStatusFlags)
{
    for (auto r = fake.rects.rbegin(); r != fake.rects.rend(); ++r)
    {
        if (r->first == id)
        {
            const std::string text = label != nullptr ? label : "";
            // One with no visible name of its own keeps its hidden one.
            const std::size_t hidden = text.find("##");
            fake.items.push_back(Item{r->second, text.substr(0, hidden > 0 ? hidden : text.npos)});
            return;
        }
    }
}

void ImGuiTestEngineHook_Log(ImGuiContext*, const char*, ...) {}
const char* ImGuiTestEngine_FindItemDebugLabel(ImGuiContext*, ImGuiID)
{
    return nullptr;
}

// window.hpp, as the program sees it.
namespace viewer
{
bool open_window(const std::string&, const WindowOptions&)
{
    return true;
}
void close_window() {}
void set_window_title(const std::string& title)
{
    fake.title = title;
}
bool close_requested()
{
    const bool done = fake.failed || fake.script->done();
    if (done && fake.program->gui.asks_to_quit())
    {
        click("Quit without saving"); // what a script has changed is for nobody
    }
    return done;
}
double wall_seconds()
{
    return static_cast<double>(fake.program->frames) / 60.0;
}
int render_width()
{
    return static_cast<int>(fake.width);
}
int render_height()
{
    return static_cast<int>(fake.height);
}
float display_scale()
{
    return fake.scale;
}
void* window_handle()
{
    return nullptr;
}
std::string program_directory()
{
    return {};
}
std::vector<std::string> take_dropped_files()
{
    return std::exchange(fake.dropped, {});
}
void start_interface()
{
    add_fonts();
}
void stop_interface() {}

void begin_interface()
{
    ImGuiIO& io = ImGui::GetIO();
    if (!fake.input.empty())
    {
        fake.input.front()();
        fake.input.pop_front();
    }
    else if (fake.rest > 0)
    {
        --fake.rest;
    }
    if (fake.input.empty() && fake.rest == 0 && !fake.script->done())
    {
        fake.script->resume();
    }
    io.DisplaySize = ImVec2(fake.width, fake.height);
    io.DeltaTime = 1.0F / 60.0F;
    fake.items.clear();
    fake.rects.clear();
    ImGui::NewFrame();
    ImGui::LogToBuffer();
}

bool can_draw_world(Place /*place*/)
{
    return fake.full_look;
}

std::uint64_t make_still(const Shot& shot, int width, int height, Rgb)
{
    fake.failed = fake.failed || height < 1 || width < 1;
    fake.still_worlds += shot.world != nullptr ? 1 : 0;
    fake.stills.insert(++fake.last_still);
    return fake.last_still;
}
void drop_still(std::uint64_t still)
{
    fake.failed = fake.failed || fake.stills.erase(still) != 1; // never one that is gone
    fake.dropped_now.insert(still);
}

double present(const Shot& shot, const Viewport& viewport, Rgb, bool, std::vector<std::uint8_t>*)
{
    ImGuiContext& g = *ImGui::GetCurrentContext();
    fake.text = g.LogBuffer.c_str();
    std::erase(fake.text, '\r'); // the toolkit ends a line in two characters on Windows
    g.LogBuffer.clear(); // so that finishing the log leaves the clipboard alone
    ImGui::LogFinish();
    ImGui::Render();
    fake.amber = 0;
    for (const ImDrawList* const list : ImGui::GetDrawData()->CmdLists)
    {
        for (const ImDrawCmd& command : list->CmdBuffer)
        {
            const bool font = command.TexRef._TexData != nullptr;
            fake.stale += !font && fake.dropped_now.contains(command.TexRef._TexID) ? 1 : 0;
        }
        fake.amber += static_cast<std::size_t>(std::count_if(
            list->VtxBuffer.begin(), list->VtxBuffer.end(), [](const ImDrawVert& corner) {
                return (corner.col & ~IM_COL32_A_MASK) ==
                       (widgets::color(palette::warning) & ~IM_COL32_A_MASK);
            }));
    }
    fake.dropped_now.clear();
    if (g.DebugDrawIdConflictsId != 0)
    {
        fake.failed = true;
        std::cerr << "two controls share a name\n";
    }
    for (ImTextureData* texture : ImGui::GetPlatformIO().Textures)
    {
        if (texture->Status == ImTextureStatus_WantDestroy)
        {
            texture->SetTexID(ImTextureID_Invalid);
            texture->SetStatus(ImTextureStatus_Destroyed);
        }
        else if (texture->Status != ImTextureStatus_Destroyed)
        {
            texture->SetTexID(1);
            texture->SetStatus(ImTextureStatus_OK);
        }
    }
    fake.camera = shot.camera;
    fake.world = shot.world != nullptr ? std::optional<WorldPicture>{*shot.world} : std::nullopt;
    fake.resolution = shot.resolution;
    fake.corners = shot.list.triangles.size();
    if (shot.list.triangles.size() >= 3)
    {
        std::copy_n(shot.list.triangles.begin(), 3, fake.drawn.begin());
    }
    fake.viewport = viewport;
    return fake.picture_seconds;
}

FileDialogResult open_file_dialog(void*, std::string& path)
{
    ++fake.dialogs;
    path = fake.dialog_path;
    return fake.dialog;
}
FileDialogResult save_file_dialog(void*, std::string& path, FileType)
{
    ++fake.dialogs;
    fake.suggested = path;
    path = fake.dialog_path;
    return fake.dialog;
}
} // namespace viewer

namespace
{
std::string clipboard;

// Runs the program with these options until the script ends, or, when `quits`,
// until the program does in the middle of it. Returns whether every EXPECT held,
// and what the program printed in `printed`.
bool run(const char* name, Script script, viewer::Options options = {},
         const std::string& templates = scenario_dir, std::string* printed = nullptr,
         bool quits = false, const std::string& scenes = {},
         const std::string& dialog_path = {}, const std::string& own = {})
{
    fake = FakeWindow{};
    fake.dialog_path = dialog_path;
    fake.script = &script;
    clipboard.clear();
    if (!options.frame_time)
    {
        options.frame_time = 1.0 / 60.0;
    }
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    viewer::add_fonts();
    ImGui::GetPlatformIO().Platform_SetClipboardTextFn = [](ImGuiContext*, const char* text) {
        clipboard = text;
    };
    ImGui::GetCurrentContext()->TestEngineHookItems = true;
    viewer::configure_toolkit();

    std::ostringstream out;
    std::ostringstream errors;
    report(); // takes hold of stderr before it is caught
    std::streambuf* const cout_was = std::cout.rdbuf(out.rdbuf());
    std::streambuf* const cerr_was = std::cerr.rdbuf(errors.rdbuf());
    int code = 0;
    {
        viewer::Program program{options, viewer::Interface{templates, scenes, MALLOY_SCRIPT_DIR, own}};
        fake.program = &program;
        code = viewer::run_interactive(program);
    }
    std::cout.rdbuf(cout_was);
    std::cerr.rdbuf(cerr_was);
    if (ImGui::GetCurrentContext()->WithinFrameScope)
    {
        ImGui::EndFrame();
    }
    // What the toolkit has to say about how it was used: a font that was never
    // taken back, a group that was not ended.
    const bool clean = std::strstr(ImGui::GetCurrentContext()->DebugLogBuf.c_str(),
                                   "imgui-error") == nullptr;
    if (!clean)
    {
        std::cerr << ImGui::GetCurrentContext()->DebugLogBuf.c_str();
    }
    ImGui::DestroyContext();
    if (printed != nullptr)
    {
        *printed = out.str();
    }
    const bool good = clean && !fake.failed && script.done() != quits;
    if (!good)
    {
        std::cerr << "interface script failed: " << name << " (exit code " << code << ")\n"
                  << errors.str();
    }
    return good;
}

viewer::Options with_file(const std::string& file, bool paused = true)
{
    viewer::Options options;
    options.path = scenario_dir + "/" + file;
    options.paused = paused;
    return options;
}

// --- the scripts ---

// The first screen, and from there to a scene that plays with the keyboard only.
Script from_scenes_by_keyboard()
{
    co_await settle();
    EXPECT(ui().start_shown() && !ui().scenes_open());
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    EXPECT(ui().scenes_open());
    EXPECT(shows("What do you want to work with?"));
    EXPECT(shows("{ Find by name or by what it shows }"));
    // The first scene is chosen from the start, with what it shows under the list.
    EXPECT(ui().picker().chosen() != nullptr);
    EXPECT(ui().picker().chosen()->file_name == "inclined_orbits.scn");
    EXPECT(shows("3 bodies, 12,000 steps, 12 T. inclined_orbits.scn"));
    // The search field has the focus.
    type("gyro");
    co_await settle();
    EXPECT(ui().picker().search() == "gyro");
    EXPECT(ui().picker().rows().size() == 2);
    EXPECT(ui().picker().chosen() != nullptr);
    EXPECT(ui().picker().chosen()->file_name == "gyroscope.scn");
    key(ImGuiKey_Tab); // the kind that is listed
    key(ImGuiKey_Tab); // and the list
    co_await settle();
    EXPECT(focused() == "rows");
    key(ImGuiKey_Enter);
    co_await frames(6);

    // Open: at step 0 and paused, with the focus on Play and the drawer gone.
    EXPECT(!ui().scenes_open());
    EXPECT(shows("Gyroscope"));
    EXPECT(shown_step() == 0);
    EXPECT(!playing());
    EXPECT(focused() == "Play");
    EXPECT(fake.title == "MalloySim - Gyroscope");
    co_await frames(20);
    EXPECT(shown_step() == 0);

    // Space plays and pauses, and the button keeps its place and the focus.
    key(ImGuiKey_Space);
    co_await frames(10);
    EXPECT(playing());
    EXPECT(shown_step() > 0);
    EXPECT(focused() == "Pause");
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(!playing());
    const std::uint64_t at = shown_step();
    co_await frames(10);
    EXPECT(shown_step() == at);
    EXPECT(focused() == "Play");
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_step() == at + 1);
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(!playing());
    EXPECT(shown_step() == 0);
}

// Every button of the bar with the mouse.
Script bar_by_mouse()
{
    co_await settle();
    EXPECT(!ui().scenes_open());
    EXPECT(!playing());
    EXPECT(shown_step() == 0);
    EXPECT(shows("0.000 T")); // as many digits as the step size has
    EXPECT(shows("1 T a second"));
    click("One step");
    co_await settle();
    EXPECT(shown_step() == 1);
    EXPECT(shows("0.001 T"));
    click("Play");
    co_await frames(30);
    EXPECT(playing());
    EXPECT(shown_step() > 300);
    EXPECT(!find("Play")); // one button plays and pauses
    click("One step"); // does nothing while it runs
    click("Pause");
    co_await settle();
    EXPECT(!playing());

    // Speed: powers of two to either end, where the button stops.
    for (int i = 0; i < 8; ++i)
    {
        click("Slower");
    }
    co_await settle();
    EXPECT(shows("1/64 T a second"));
    for (int i = 0; i < 7; ++i)
    {
        click("Faster");
    }
    co_await settle();
    EXPECT(shows("2 T a second"));
    key(ImGuiKey_RightBracket);
    co_await settle();
    EXPECT(shows("4 T a second"));
    key(ImGuiKey_LeftBracket);
    key(ImGuiKey_LeftBracket);
    co_await settle();
    EXPECT(shows("1 T a second"));

    // To the start while it runs: paused there, and the speed is kept.
    key(ImGuiKey_RightBracket);
    click("Play");
    co_await frames(5);
    click("Start");
    co_await frames(10);
    EXPECT(!playing());
    EXPECT(shown_step() == 0);
    EXPECT(shows("2 T a second"));
}

// A file on the command line plays at once; the end of a scene says so, and is no wall.
Script command_line_plays()
{
    co_await frames(5);
    EXPECT(playing());
    EXPECT(shown_step() > 0);
    co_await frames(30);
    EXPECT(!playing());
    EXPECT(shows(at_the_end));
    EXPECT(shown_step() == 200);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_step() == 201);
    EXPECT(!shows(at_the_end));
    key(ImGuiKey_Space);
    co_await frames(10);
    EXPECT(playing());
    EXPECT(shown_step() > 250);
}

// Nothing is lost by leaving a scene that is at its end, so nothing is asked.
Script leaving_at_the_end()
{
    co_await frames(35);
    EXPECT(shows(at_the_end));
    ui().request(scenario_dir + "/box_stack.scn");
    co_await frames(5);
    EXPECT(fake.title == "MalloySim - Box stack");
    EXPECT(shown_step() == 0);
    EXPECT(!playing());
}

// The timeline: dragged with the mouse, moved with the keys, and played on from there.
Script going_back()
{
    co_await settle();
    click("Play");
    co_await frames(60);
    click("Pause");
    co_await settle();
    const std::uint64_t far = shown_step();
    EXPECT(far > 900 && far < 1500);
    // It is as long as the scene, and what a drag asks for is where the pointer is.
    const ImRect line = *find("Timeline");
    EXPECT(line.Min.x == 0.0F && line.Max.x == 1280.0F);
    const float y = line.GetCenter().y;
    mouse_to(128.0F, y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(64.0F, y);
    co_await frames(4);
    EXPECT(shown_step() == 600);
    EXPECT(shows("Step 600, 0.6 T")); // what the pointer is on
    mouse_to(32.0F, y);
    co_await frames(4);
    EXPECT(shown_step() == 300);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(shown_step() == 300);
    EXPECT(!playing());

    // Ahead of what was reached: it is worked out on the way there.
    click_at(640.0F, y);
    for (int i = 0; i < 200 && playing(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shown_step() == 6000);

    // With the keys, once it has the focus: a click gives it that.
    key(ImGuiKey_LeftArrow);
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shown_step() == 5998);
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(shown_step() == 5999);
    key(ImGuiKey_PageDown);
    co_await settle();
    EXPECT(shown_step() == 5399);
    key(ImGuiKey_Home);
    co_await settle();
    EXPECT(shown_step() == 0);
    key(ImGuiKey_End); // what was reached, not the end of the scene
    co_await settle();
    EXPECT(shown_step() == 6000);
    key(ImGuiKey_Space);
    co_await frames(5);
    EXPECT(playing());

    // A run that was playing plays on from where it is taken.
    click_at(64.0F, y);
    co_await frames(10);
    EXPECT(playing());
    EXPECT(shown_step() >= 600 && shown_step() < 1000);
    click("Start");
    co_await settle();
    EXPECT(shown_step() == 0);
}

// Past the end of the scene the timeline grows with the run. A press near its right end
// asks for the step that it says, however long it is held.
Script past_the_end()
{
    co_await frames(35);
    EXPECT(shows(at_the_end));
    click("Play");
    co_await frames(20);
    click("Pause");
    co_await settle();
    const std::uint64_t reached = shown_step();
    EXPECT(reached > 250 && reached < 1000);
    mouse_to(1275.0F, find("Timeline")->GetCenter().y);
    mouse(ImGuiMouseButton_Left, true);
    co_await frames(60);
    EXPECT(shown_step() > reached && shown_step() < 2 * reached);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(shown_step() < 2 * reached);
}

// How far down a part that scrolls is, from 0 to 1; -1 when it is not there or has
// nothing to scroll.
float scrolled(const std::string& name)
{
    for (const ImGuiWindow* w : ImGui::GetCurrentContext()->Windows)
    {
        if (w->WasActive && std::string{w->Name}.find(name) != std::string::npos &&
            w->ScrollMax.y > 0.0F)
        {
            return w->Scroll.y / w->ScrollMax.y;
        }
    }
    return -1.0F;
}

// Every row of numbers of a thing can be brought into sight with the arrow keys.
Script rows_by_keyboard()
{
    fake.width = 480.0F;
    fake.height = 360.0F;
    co_await settle();
    ui().select(thing("box_stack.scn", EntityKind::Body, 0));
    co_await settle();
    key(ImGuiKey_Tab);
    key(ImGuiMod_Shift | ImGuiKey_F6);
    for (int i = 0; i < 20 && focused() != "Close"; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
    }
    EXPECT(focused() == "Close");
    EXPECT(scrolled("rows") == 0.0F);
    for (int i = 0; i < 80 && scrolled("rows") < 0.999F; ++i)
    {
        key(ImGuiKey_DownArrow);
        co_await settle();
    }
    EXPECT(scrolled("rows") > 0.999F);
    // A row name has no use for the space bar, which still plays.
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(playing());
}

// What a low window cuts off in Help is reached with the keys.
Script reading_by_keyboard()
{
    fake.width = 480.0F;
    fake.height = 360.0F;
    co_await settle();
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(focused() == "Close");
    key(ImGuiKey_DownArrow);
    co_await settle();
    EXPECT(focused() == "Close");
    EXPECT(scrolled("help text") > 0.0F);
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Single-key shortcuts (the ones above)");
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(scrolled("help text") > 0.999F);
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Close");
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().help_open());

    // The scenes: the two buttons stay in sight however low the window is.
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    EXPECT(ui().scenes_open());
    EXPECT(focused() == "##search");
    for (const char* label : {"Open this scene", "Open a file"})
    {
        EXPECT(find(label).has_value());
        EXPECT(find(label)->Max.y <= ui().layout().bar.y);
    }
}

// Selecting: with a click in the world, in the list, and with the arrows; what is then
// said about it; and what clears it.
Script selection()
{
    const auto box = [](std::size_t i) { return thing("box_stack.scn", EntityKind::Body, i); };
    const Id ground = thing("box_stack.scn", EntityKind::Plane, 0);
    co_await settle();
    const viewer::Rect whole = ui().view();
    // The middle box of the stack is a little under the middle of the fitted view.
    click_at(whole.x + whole.w * 0.5F, whole.y + whole.h * 0.58F);
    co_await settle();
    EXPECT(ui().selection() == box(1));
    EXPECT(ui().thing_open());
    EXPECT(shows("Box 2"));
    EXPECT(shows("Position (world)"));
    EXPECT(shows("Collision shape"));
    EXPECT(ui().view().w == whole.w - 300.0F); // the world moves over for its numbers
    const viewer::Rect view = ui().view();

    // It outlives steps and a way back, and the rows are of the current step.
    key(ImGuiKey_N);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(ui().selection() == box(1));
    EXPECT(shows("At step 2"));
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(ui().selection() == box(1));
    EXPECT(shows("At step 0"));

    // A drag turns the view and is not a click, also when it ends on an object.
    const viewer::CameraSetup before = fake.camera;
    mouse_to(view.x + view.w * 0.2F, view.y + view.h * 0.5F);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(view.x + view.w * 0.4F, view.y + view.h * 0.5F);
    mouse_to(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(std::memcmp(before.position, fake.camera.position, sizeof before.position) != 0);
    EXPECT(ui().selection() == box(1));

    // Empty space clears it, and so does Esc.
    click_at(view.x + view.w * 0.9F, view.y + 60.0F);
    co_await settle();
    EXPECT(ui().selection() == no_id);
    EXPECT(!ui().thing_open());
    EXPECT(ui().view().w == whole.w);
    click_at(whole.x + whole.w * 0.5F, whole.y + whole.h * 0.58F);
    co_await settle();
    EXPECT(ui().selection() != no_id);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().selection() == no_id);

    // And the button of its drawer.
    click_at(whole.x + whole.w * 0.5F, whole.y + whole.h * 0.58F);
    co_await settle();
    click("Close");
    co_await settle();
    EXPECT(ui().selection() == no_id && !ui().thing_open());

    // The list: its heading is no object, the rows are, and the arrows move. A list
    // that is all in sight has nothing to search it with.
    click("Things in this scene");
    co_await settle();
    EXPECT(ui().things_open());
    EXPECT(!find("##find"));
    const ImRect list = *find("rows");
    click_at(list.Min.x + 60, list.Min.y + 13);
    co_await settle();
    EXPECT(ui().selection() == no_id);
    click_at(list.Min.x + 60, list.Min.y + 26 + 13);
    co_await settle();
    EXPECT(ui().selection() == box(0));
    EXPECT(ui().things_open()); // choosing is not going there
    key(ImGuiKey_DownArrow);
    key(ImGuiKey_DownArrow);
    co_await settle();
    EXPECT(ui().selection() == box(2));
    key(ImGuiKey_DownArrow); // over the next heading
    co_await settle();
    EXPECT(ui().selection() == ground);
    key(ImGuiKey_DownArrow); // the end
    key(ImGuiKey_Home);
    co_await settle();
    EXPECT(ui().selection() == box(0));
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(ui().selection() == ground);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().thing_open());
    EXPECT(shows("Plane offset"));
    // With a double click too.
    click("Things in this scene");
    co_await settle();
    click_at(find("rows")->Min.x + 60, find("rows")->Min.y + 2 * 26 + 13);
    mouse(ImGuiMouseButton_Left, true);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(ui().thing_open());
    EXPECT(ui().selection() == box(1));
}

// A long list is searched by name, and Enter takes what was found.
Script finding_a_thing()
{
    co_await settle();
    click("Things in this scene");
    co_await settle();
    click("##find");
    type("le 12");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().selection() == thing("hard_sphere_gas.scn", EntityKind::Body, 11));
    click("##find");
    key(ImGuiKey_End);
    type("x");
    co_await settle();
    EXPECT(shows("Nothing here is called \"le 12x\"."));
    click("What is shown");
    co_await settle();
    EXPECT(!find("Names")); // too many to read, so there is no switch for them
}

// The names over the world: on for a few bodies in space, and one that would stand on
// another is left out.
Script names_in_the_world()
{
    co_await settle();
    EXPECT(ui().names());
    click("What is shown");
    co_await settle();
    EXPECT(shows("[x] Names"));
    EXPECT(shows("[x] Trails"));
    click("Names");
    co_await settle();
    EXPECT(!ui().names());
    EXPECT(shows("[ ] Names"));
    ui().request(scenario_dir + "/box_stack.scn");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Box stack");
    EXPECT(!ui().names());
    click("What is shown");
    co_await settle();
    EXPECT(!find("Trails") && !find("True size")); // these leave none, and have a size
    click("Close");
    co_await settle();
    EXPECT(!shows("Names"));
}

// The camera on an object that moves: it stays on it until something else is asked
// for, and keeping everything in view and following give way to each other.
Script following()
{
    const Id box = thing("box_drop.scn", EntityKind::Body, 0);
    co_await settle();
    ui().select(box);
    click("Camera");
    co_await settle();
    EXPECT(shows("[x] Keep everything in view"));
    EXPECT(shows("Follow Box 1"));
    click("Follow");
    co_await settle();
    EXPECT(shows("Following Box 1"));
    EXPECT(shows("[ ] Keep everything in view"));
    click("Play");
    co_await frames(200);
    click("Pause");
    co_await settle();
    // In the middle of the view is the body: a click there finds it again.
    ui().select(no_id);
    co_await settle();
    const viewer::Rect view = ui().view();
    click_at(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    co_await settle();
    EXPECT(ui().selection() == box);
    EXPECT(shows("Follow Box 1")); // letting go of the object ended it
    click("Follow");
    co_await settle();
    click("Keep everything in view");
    co_await settle();
    EXPECT(shows("[x] Keep everything in view"));
    EXPECT(shows("Follow Box 1"));
    click("Follow");
    co_await settle();
    click("Fit everything");
    co_await settle();
    EXPECT(shows("Follow Box 1"));
    EXPECT(shows("[ ] Keep everything in view"));
}

// The standard views, from the card and by key.
Script looking_from()
{
    co_await settle();
    click("Camera");
    co_await settle();
    click("Top");
    co_await settle();
    const auto across = [] {
        return std::hypot(fake.camera.position[0], fake.camera.position[1]);
    };
    const auto above = [] { return fake.camera.position[2]; };
    EXPECT(across() < 0.05F * above());
    key(ImGuiKey_2);
    co_await settle();
    EXPECT(std::abs(above()) < 1e-3F * across());
    EXPECT(fake.camera.position[1] < 0.0F); // in front, x to the right
    key(ImGuiKey_3);
    co_await settle();
    EXPECT(fake.camera.position[0] > 0.0F);
    EXPECT(std::abs(fake.camera.position[1]) < 1e-3F * across());
    key(ImGuiKey_4);
    co_await settle();
    EXPECT(above() > 0.2F * across());
    EXPECT(shows("[x] Keep everything in view")); // the side it is seen from is not the fit
}

// A hundred and twenty things done at random while it runs; what is copied at the end
// is what a plain loop of the scenario comes to.
Script busy_hands()
{
    co_await settle();
    std::mt19937 random{81};
    const auto pick = [&random](float low, float high) {
        return std::uniform_real_distribution<float>{low, high}(random);
    };
    const float line = find("Timeline")->GetCenter().y;
    for (int i = 0; i < 120; ++i)
    {
        const viewer::Rect view = ui().view();
        switch (random() % 9)
        {
        case 0:
        case 1:
            click(playing() ? "Pause" : "Play");
            break;
        case 2:
            click("One step");
            break;
        case 3:
            click_at(pick(view.x, view.x + view.w), pick(view.y + 60, view.y + view.h - 20));
            break;
        case 4:
            click(random() % 2 == 0 ? "World" : "Lab");
            break;
        case 5:
            click("Things in this scene");
            break;
        case 6:
            fake.input.emplace_back([] { ImGui::GetIO().AddMouseWheelEvent(0, 1); });
            break;
        case 7:
            click_at(pick(0.0F, 1280.0F), line); // another moment
            break;
        default:
            click(random() % 2 == 0 ? "Faster" : "Slower");
            break;
        }
        co_await settle();
    }
    // To one step in the middle of it, by way of a place near it and the arrow keys.
    if (playing())
    {
        click("Pause");
    }
    key(ImGuiKey_R);
    co_await settle();
    click_at(1.0F, line); // gives it the focus
    key(ImGuiKey_Home);
    co_await settle();
    for (int i = 0; i < 1234; ++i)
    {
        fake.input.emplace_back([] { ImGui::GetIO().AddKeyEvent(ImGuiKey_RightArrow, true); });
        fake.input.emplace_back([] { ImGui::GetIO().AddKeyEvent(ImGuiKey_RightArrow, false); });
    }
    co_await settle();
    EXPECT(shown_step() == 1234);
    ui().show(viewer::Tab::Lab);
    co_await settle();
    click("Copy numbers");
    co_await settle();
}

// Opening another scene over a run that is under way: the question, "no", "yes", and a
// file that will not open.
Script replacing_a_run()
{
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(playing());
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await frames(10);
    EXPECT(ui().scenes_open());
    EXPECT(playing()); // the drawer stands beside the world, which goes on
    click("Close");
    co_await settle();
    EXPECT(!ui().scenes_open());
    click("Pause");
    co_await settle();
    const std::uint64_t at = shown_step();

    // A bad file: the reason is in the drawer, and the run is as it was.
    ui().request("no/such/file.scn");
    co_await settle();
    EXPECT(ui().scenes_open());
    EXPECT(shows("Error: file.scn could not be loaded"));
    click("Copy error");
    co_await settle();
    EXPECT(clipboard.find("file.scn could not be loaded\n") == 0);
    click("Dismiss");
    co_await settle();
    EXPECT(!shows("could not be loaded"));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().scenes_open());
    EXPECT(shown_step() == at);
    EXPECT(fake.title == "MalloySim - Inclined orbits");

    // A good one asks first, and the safe answer has the focus.
    const std::string question =
        "Open Box stack and leave the current run at step " + std::to_string(at) + "?";
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    EXPECT(shows(question));
    EXPECT(focused() == "Cancel");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!shows(question));
    EXPECT(shown_step() == at);
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!shows(question));
    EXPECT(fake.title == "MalloySim - Inclined orbits");
    ui().select(thing("inclined_orbits.scn", EntityKind::Body, 2));
    key(ImGuiKey_RightBracket);
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    click("Open it");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Box stack");
    EXPECT(shown_step() == 0);
    EXPECT(!playing());
    EXPECT(shows("1 T a second"));
    EXPECT(ui().selection() == no_id);

    // From the drawer the question stands on top of it, and the run waits.
    click("Play");
    co_await frames(5);
    click("Menu");
    co_await settle();
    click("Scenes");
    co_await settle();
    EXPECT(ui().scenes_open());
    type("helix"); // the first that fits is chosen, and Enter opens it at once
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Open Magnetic helix and leave the current run at step "));
    EXPECT(!playing());
    EXPECT(focused() == "Cancel");
    key(ImGuiKey_Escape); // only the question
    co_await settle();
    EXPECT(ui().scenes_open());
    EXPECT(ui().picker().waiting() == nullptr);
    click("Open this scene");
    co_await settle();
    EXPECT(ui().picker().waiting() != nullptr);
    click("Open it");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Magnetic helix");
    EXPECT(!ui().scenes_open());
}

// Files from outside: the system's dialog, the path field, and the mouse.
Script opening_files()
{
    co_await settle();
    fake.dialog = viewer::FileDialogResult::Canceled;
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    EXPECT(fake.dialogs == 1);
    EXPECT(!ui().scenes_open());
    fake.dialog = viewer::FileDialogResult::Chosen;
    fake.dialog_path = scenario_dir + "/spring_tetrahedron.scn";
    click("Menu");
    co_await settle();
    click("Open a file");
    co_await frames(6);
    EXPECT(fake.dialogs == 2);
    EXPECT(fake.title == "MalloySim - Spring tetrahedron");

    fake.dialog = viewer::FileDialogResult::Unavailable;
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    EXPECT(ui().path_open());
    EXPECT(shows("Type or paste the path of a scene, a scenario, a script or a node"));
    // Keys are text now, and not shortcuts.
    type("r n");
    key(ImGuiKey_N);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shown_step() == 0);
    key(ImGuiKey_Escape); // from inside the field
    co_await settle();
    EXPECT(!ui().path_open());
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("\"" + scenario_dir + "/magnetic_helix.scn\" ");
    key(ImGuiKey_Enter);
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Magnetic helix");

    fake.dropped = {scenario_dir + "/box_stack.scn", scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(shows("Drop one file at a time."));
    EXPECT(fake.title == "MalloySim - Magnetic helix");
    fake.dropped = {scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(shows("This is a 2D scenario (type nbody)."));
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Box stack");
    EXPECT(!ui().scenes_open());
}

// A file on the command line that will not open shows the scenes with why; and a folder
// without any says so.
Script nothing_to_offer()
{
    co_await settle();
    EXPECT(ui().scenes_open());
    EXPECT(shows("Error: missing.scn could not be loaded"));
    EXPECT(shows("No scenes were found in "));
    EXPECT(shows("What do you want to work with?"));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().scenes_open());
    // With nothing open there is nothing to play, and no scenes to try.
    EXPECT(!find("Play") && !find("Camera"));
    EXPECT(!shows("Try one of these"));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(shows("What do you want to work with?"));
    EXPECT(!ui().things_open());
    EXPECT(!find("Names"));
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await frames(3); // and here the program ends, which run() is told to expect
}

// Moving with the keyboard: parts of the window with F6, controls with Tab, and the
// camera with the arrows.
Script keyboard_everywhere()
{
    co_await settle();
    // Every control of the window can be reached with Tab, in reading order, and the
    // last leads back to the first.
    std::vector<std::string> seen;
    for (int i = 0; i < 40; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
        seen.push_back(focused());
        if (seen.size() > 3 && seen.back() == seen.front())
        {
            break;
        }
    }
    EXPECT(seen.back() == seen.front());
    const auto place = [&seen](const std::string& label) {
        return std::find(seen.begin(), seen.end(), label) - seen.begin();
    };
    const auto last = static_cast<std::ptrdiff_t>(seen.size());
    const std::vector<std::string> order{
        "world", "Menu", "World", "Lab", "Play", "One step", "Slower",
        "Faster", "Things in this scene", "What is shown", "Camera", "Help", "Timeline"};
    for (const std::string& label : order)
    {
        if (place(label) == last)
        {
            report() << "Tab never reaches " << label << '\n';
        }
        EXPECT(place(label) != last);
    }
    EXPECT(place("Menu") < place("Lab"));
    EXPECT(place("One step") < place("Faster"));
    EXPECT(place("Camera") < place("Timeline"));
    EXPECT(shown_step() == 0); // walking around presses nothing

    // F6 goes round the parts. In the world the arrows step and move the camera, and
    // not the focus.
    for (int i = 0; i < 6 && focused() != "world"; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
    }
    EXPECT(focused() == "world");
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(shown_step() == 1);
    const double near = eye_distance();
    key(ImGuiKey_PageDown);
    co_await settle();
    EXPECT(eye_distance() > 1.1 * near);
    key(ImGuiKey_F);
    co_await settle();
    const viewer::CameraSetup before = fake.camera;
    key(ImGuiMod_Ctrl | ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shown_step() == 1);
    EXPECT(std::abs(before.position[2] - fake.camera.position[2]) < 1e-4);
    const float* a = before.position;
    const float* b = fake.camera.position;
    const double turned =
        std::acos((a[0] * b[0] + a[1] * b[1]) /
                  (std::hypot(a[0], a[1]) * std::hypot(b[0], b[1]))) *
        180.0 / 3.14159265358979323846;
    EXPECT(std::abs(turned - 5.0) < 0.01);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(playing());
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(!playing());
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Start");
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Menu");
    key(ImGuiKey_Tab); // and back again, from one part into another
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Menu");
    key(ImGuiMod_Shift | ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Start");

    // With the scenes open there is no part that swallows the focus.
    ui().open_scenes();
    co_await settle();
    std::vector<std::string> round;
    for (int i = 0; i < 4; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
        round.push_back(focused());
    }
    EXPECT((round == std::vector<std::string>{"Start", "World", "world", "##search"}));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().scenes_open());

    // In the lab it is the numbers' turn too.
    ui().show(viewer::Tab::Lab);
    co_await settle();
    for (int i = 0; i < 8 && focused() != "(unlabelled)"; ++i)
    {
        key(ImGuiKey_F6); // to the choice of the quantity, which tells the hooks no name
        co_await settle();
    }
    EXPECT(focused() == "(unlabelled)");
    for (int i = 0; i < 20 && focused() != "Copy numbers"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "Copy numbers");
    EXPECT(ui().trails());
    key(ImGuiKey_T);
    co_await settle();
    EXPECT(!ui().trails());
    key(ImGuiKey_T);

    // Help opens over it all and gives the focus back.
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(ui().help_open());
    EXPECT(shows("Half and twice the speed"));
    const std::uint64_t at = shown_step();
    EXPECT(scrolled("help text") == 0.0F); // the keys move the text
    key(ImGuiKey_DownArrow);
    co_await settle();
    const float one = scrolled("help text");
    EXPECT(one > 0.0F);
    key(ImGuiKey_PageDown);
    co_await settle();
    EXPECT(scrolled("help text") > 2.0F * one);
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(scrolled("help text") == 1.0F);
    key(ImGuiKey_N); // not while a dialog is open
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(shown_step() == at);
    EXPECT(!ui().help_open());
    EXPECT(focused() == "Copy numbers");
}

// The direction from what the camera looks at to the camera, in degrees.
double azimuth()
{
    return std::atan2(fake.camera.position[1], fake.camera.position[0]) * 180.0 /
           3.14159265358979323846;
}

void drag(ImGuiMouseButton button, float x, float y, float by, int parts)
{
    mouse_to(x, y);
    mouse(button, true);
    for (int i = 1; i <= parts; ++i)
    {
        mouse_to(x + by * static_cast<float>(i) / static_cast<float>(parts), y);
    }
    mouse(button, false);
}

// The camera with the mouse: turn, move, come closer, and the two controls for its fit.
Script camera_by_mouse()
{
    co_await settle();
    const viewer::Rect view = ui().view();
    const float x = view.x + view.w * 0.3F;
    const float y = view.y + view.h * 0.5F;

    // All of a drag counts, in one piece or in many.
    const double start = azimuth();
    drag(ImGuiMouseButton_Left, x, y, 80.0F, 1);
    co_await settle();
    const double once = azimuth() - start;
    EXPECT(std::abs(once) > 5.0);
    drag(ImGuiMouseButton_Left, x, y, 80.0F, 8);
    co_await settle();
    EXPECT(std::abs(azimuth() - start - 2.0 * once) < 0.01);

    // The wheel: up is closer, and the fit then lets go.
    const double far = eye_distance();
    fake.input.emplace_back([] { ImGui::GetIO().AddMouseWheelEvent(0, 1); });
    co_await settle();
    EXPECT(eye_distance() < 0.95 * far);
    fake.input.emplace_back([] { ImGui::GetIO().AddMouseWheelEvent(0, -1); });
    co_await settle();
    EXPECT(std::abs(eye_distance() / far - 1.0) < 1e-4);

    // The right button moves what is looked at and keeps the direction.
    const std::array<float, 3> before = fake.drawn;
    const double direction = azimuth();
    drag(ImGuiMouseButton_Right, x, y, 60.0F, 3);
    co_await settle();
    EXPECT(std::hypot(fake.drawn[0] - before[0], fake.drawn[1] - before[1]) > 0.01 * far);
    EXPECT(std::abs(azimuth() - direction) < 0.01);
    EXPECT(ui().selection() == no_id);

    // Fitting brings it back; keeping everything in view is a switch.
    click("Camera");
    co_await settle();
    click("Fit everything");
    co_await settle();
    EXPECT(std::hypot(fake.drawn[0] - before[0], fake.drawn[1] - before[1]) < 1e-4 * far);
    const bool fitting = shows("[x] Keep everything in view");
    click("Keep everything in view");
    co_await settle();
    EXPECT(shows("[x] Keep everything in view") != fitting);
    key(ImGuiKey_A);
    co_await settle();
    EXPECT(shows("[x] Keep everything in view") == fitting);
}

// Space belongs to the control that has the focus, on a card too, and keys that are
// text in a field are nothing else.
Script space_on_a_control()
{
    co_await settle();
    click("What is shown");
    co_await settle();
    for (int i = 0; i < 40 && focused() != "Trails"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "Trails");
    key(ImGuiKey_Space);
    co_await frames(5);
    EXPECT(!ui().trails());
    EXPECT(!playing());
    EXPECT(shown_step() == 0);
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    click("##Fixed timestep ");
    for (const ImGuiKey k : {ImGuiKey_N, ImGuiKey_T, ImGuiKey_RightBracket})
    {
        key(k);
    }
    type("2");
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(!ui().trails());
    EXPECT(shows("1 T a second"));
}

// A file that arrives while a dialog is open or the run plays: one dialog at a time,
// the run waits, and every answer works.
Script arriving_files()
{
    co_await settle();
    click("One step");
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(ui().help_open());
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await settle();
    EXPECT(!ui().help_open());
    EXPECT(shows("leave the current run at step 1?"));
    click("Open it");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Box stack");

    // Over the path field.
    click("One step");
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    EXPECT(ui().path_open());
    fake.dropped = {scenario_dir + "/inclined_orbits.scn"};
    co_await settle();
    EXPECT(!ui().path_open());
    click("Open it");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Inclined orbits");

    // While it plays: the question names a step that stands still.
    click("Play");
    co_await frames(10);
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await settle();
    EXPECT(!playing());
    const std::string question =
        "leave the current run at step " + std::to_string(shown_step()) + "?";
    co_await frames(5);
    EXPECT(shows(question));
    click("Cancel");
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(playing());
    // Several at once are refused, and that pauses it too.
    fake.dropped = {scenario_dir + "/box_stack.scn", scenario_dir + "/box_drop.scn"};
    co_await settle();
    EXPECT(shows("Drop one file at a time."));
    EXPECT(!playing());

    // The system's dialog swallows the release of the key that opened it.
    fake.dialog = viewer::FileDialogResult::Canceled;
    const int asked = fake.dialogs;
    for (int i = 1; i <= 3; ++i)
    {
        fake.input.emplace_back([] {
            ImGui::GetIO().AddKeyEvent(ImGuiMod_Ctrl, true);
            ImGui::GetIO().AddKeyEvent(ImGuiKey_O, true);
        });
        co_await settle();
        EXPECT(fake.dialogs == asked + i);
    }
}

bool tooltip_inside()
{
    for (const ImGuiWindow* w : ImGui::GetCurrentContext()->Windows)
    {
        if ((w->Flags & ImGuiWindowFlags_Tooltip) != 0 && w->WasActive && !w->Hidden)
        {
            return w->Pos.x >= 0.0F && w->Pos.x + w->Size.x <= fake.width + 1.0F;
        }
    }
    return false;
}

// What the graph shows, its samples with the keyboard and the mouse, and that it is of
// the same moment as the world.
Script reading_a_graph()
{
    co_await settle();
    for (int i = 0; i < 4; ++i)
    {
        key(ImGuiKey_N);
    }
    click("Lab");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Lab);
    EXPECT(shows("{ Total energy }"));
    EXPECT(shows("at step 4"));
    const ImRect under = *find("graph"); // the choice of the quantity is right above it
    click_at(under.Min.x + 150.0F, under.Min.y - 36.0F);
    co_await settle();
    click("Kinetic energy");
    co_await settle();
    EXPECT(shows("{ Kinetic energy }"));
    EXPECT(!shows("{ Total energy }"));

    // From the choice of the quantity, Tab leads to the graph.
    for (int i = 0; i < 40 && focused() != "graph"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "graph");
    EXPECT(shows("Step 4, time 0.04: "));
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shows("Step 3, time 0.03: "));
    EXPECT(shown_step() == 4);
    key(ImGuiKey_Home);
    key(ImGuiKey_LeftArrow); // the first
    co_await settle();
    EXPECT(shows("Step 0, time 0: "));
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(shows("Step 1, time 0.01: "));
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(shows("Step 4, time 0.04: "));
    EXPECT(tooltip_inside()); // at the last sample too

    // With the mouse: what is under the pointer, also after a click. The arrow keys
    // then work at once, from where they were: the latest.
    const ImRect graph = *find("graph");
    click_at(graph.GetCenter().x, graph.GetCenter().y);
    co_await settle();
    EXPECT(shows("Step 2, time 0.02: "));
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shows("Step 3, time 0.03: "));

    // Taken back, the numbers and the mark are of that step, and what is known of the
    // later ones stays on the graph.
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(shows("at step 0"));
    EXPECT(!shows("at step 4"));
    click("Copy numbers");
    co_await settle();
    EXPECT(clipboard.find("Step 0\n") == 0);
    EXPECT(clipboard.find("Total energy") != std::string::npos);
    click("Copy run details");
    co_await settle();
    EXPECT(clipboard.find("spring_tetrahedron.scn") != std::string::npos);

    // The setting for single keys stands in the help as well.
    key(ImGuiKey_F1);
    co_await settle();
    key(ImGuiKey_Tab);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(!ui().single_keys());
}

// What is copied of a thing: its name, the step and its values.
Script copying_a_thing()
{
    co_await settle();
    key(ImGuiKey_N);
    ui().select(thing("box_stack.scn", EntityKind::Body, 1));
    co_await settle();
    click("Copy");
    co_await settle();
    EXPECT(clipboard.find("Box 2, step 1\n") == 0);
    EXPECT(clipboard.find("Position (world)") != std::string::npos);
    EXPECT(clipboard.find("Total energy") == std::string::npos);
}

// A display that cannot keep up, and a picture that cannot hold everything.
Script warnings()
{
    co_await settle();
    EXPECT(shows("Warning"));
    EXPECT(shows(" things are not drawn, because their values are not finite."));
    EXPECT(!shows("Running behind"));
    click("Play");
    co_await frames(3);
    EXPECT(shows("Running behind"));
}

// Turning the single keys off leaves every function, and only the keys go.
Script without_single_keys()
{
    co_await settle();
    click("Menu");
    co_await settle();
    EXPECT(shows("Single-key shortcuts on"));
    click("Single-key shortcuts");
    co_await settle();
    EXPECT(!ui().single_keys());
    EXPECT(shows("Single-key shortcuts off"));
    key(ImGuiKey_Escape);
    co_await settle();
    for (const ImGuiKey k : {ImGuiKey_N, ImGuiKey_R, ImGuiKey_RightBracket, ImGuiKey_T,
                             ImGuiKey_A, ImGuiKey_F})
    {
        key(k);
    }
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(!playing());
    EXPECT(shows("1 T a second"));
    EXPECT(ui().trails());
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    co_await settle();
    EXPECT(ui().ui_percent() == 125);
    click("What is shown");
    co_await settle();
    click("Trails");
    co_await settle();
    EXPECT(!ui().trails());
}

// The look of the world: the full one where the computer can draw it, less of it when
// that takes too long, and whatever the person says.
Script look_of_the_world()
{
    co_await settle();
    EXPECT(!fake.world.has_value()); // this computer cannot
    EXPECT(shows("this computer cannot draw the full look"));
    fake.full_look = true;
    co_await settle();
    EXPECT(fake.world.has_value());
    EXPECT(fake.world->balls.size() == 3);
    EXPECT(fake.resolution == 1.0F);
    const float ball = fake.world->balls[0].radius;
    EXPECT(!shows("to keep up"));
    fake.picture_seconds = 0.2;
    co_await frames(30);
    EXPECT(fake.world.has_value());
    EXPECT(fake.resolution < 1.0F);
    EXPECT(shows("Drawn less sharp, to keep up"));
    co_await frames(30);
    EXPECT(!fake.world.has_value());
    EXPECT(shows("Drawn simply, to keep up"));

    click("What is shown");
    co_await settle();
    click("Full");
    co_await settle();
    EXPECT(fake.world.has_value());
    co_await frames(80); // however slow it gets
    EXPECT(fake.world.has_value());
    EXPECT(fake.resolution == 1.0F);
    click("True size");
    co_await settle();
    EXPECT(fake.world->balls[0].radius < 0.5F * ball);
    click("Simple");
    co_await settle();
    EXPECT(!fake.world.has_value());
    EXPECT(!shows("to keep up"));
    fake.picture_seconds = 0.0;
    click("Automatic");
    co_await settle();
    EXPECT(fake.world.has_value());
    EXPECT(shown_step() == 0); // none of it touches the run
}

// The size of everything: by key and menu, and with the display's own scale.
Script scaling()
{
    fake.scale = 1.5F;
    fake.width = 1920.0F;
    fake.height = 1080.0F;
    co_await settle();
    EXPECT(ui().scale() == 1.5F);
    EXPECT(ui().layout().bar.h == 87.0F);
    EXPECT(find("Play")->GetHeight() >= 60.0F);
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    co_await settle();
    EXPECT(ui().ui_percent() == 150);
    EXPECT(ui().scale() == 2.25F);
    EXPECT(find("Play")->GetHeight() >= 90.0F);
    for (int i = 0; i < 6; ++i)
    {
        key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    }
    co_await settle();
    EXPECT(ui().ui_percent() == 200);
    key(ImGuiMod_Ctrl | ImGuiKey_Minus);
    co_await settle();
    EXPECT(ui().ui_percent() == 175);
    key(ImGuiMod_Ctrl | ImGuiKey_0);
    co_await settle();
    EXPECT(ui().ui_percent() == 100);
    EXPECT(ui().layout().bar.h == 87.0F); // nothing has built up
    // From the menu, which stays open for it.
    click("Menu");
    co_await settle();
    click("+");
    co_await settle();
    EXPECT(ui().ui_percent() == 125);
    EXPECT(shows("125 %"));
    click("-");
    co_await settle();
    EXPECT(ui().ui_percent() == 100);
    key(ImGuiKey_Escape);
    // To another display while it runs.
    fake.scale = 1.0F;
    co_await settle();
    EXPECT(ui().layout().bar.h == 58.0F);
    // Every control is big enough to hit.
    for (const char* label : {"Play", "Menu", "Lab", "Slower", "Help", "Start"})
    {
        EXPECT(find(label)->GetHeight() >= 32.0F && find(label)->GetWidth() >= 32.0F);
    }
    EXPECT(find("Timeline")->GetHeight() >= 14.0F);
}

// Small windows: nothing is lost, only moved.
Script small_windows()
{
    fake.width = 800.0F;
    fake.height = 560.0F;
    co_await settle();
    EXPECT(ui().layout().narrow);
    // One drawer at a time, whichever was asked for last.
    click("Things in this scene");
    co_await settle();
    EXPECT(ui().things_open());
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    EXPECT(ui().scenes_open() && !ui().things_open());
    click("Things in this scene");
    co_await settle();
    EXPECT(!ui().scenes_open() && ui().things_open());
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().things_open());
    // The menu ends above the bottom of the window, and scrolls to its end.
    fake.height = 300.0F;
    co_await settle();
    click("Menu");
    co_await settle();
    for (int i = 0; i < 8; ++i)
    {
        key(ImGuiKey_UpArrow); // from the top round to the last one
    }
    key(ImGuiKey_End);
    co_await settle();
    for (int i = 0; i < 20 && focused() != "Quit"; ++i)
    {
        key(ImGuiKey_DownArrow);
        co_await settle();
    }
    EXPECT(focused() == "Quit");
    EXPECT(find("Quit")->Max.y <= fake.height);
    key(ImGuiKey_Escape);
    fake.height = 560.0F;
    co_await settle();

    // Everything that stands in the bar stays inside the window.
    const std::array widths{1280.0F, 800.0F, 640.0F, 480.0F, 360.0F};
    for (const float width : widths)
    {
        fake.width = width;
        co_await frames(4);
        for (const char* label : {"Start", "Play", "One step", "Things in this scene", "Menu"})
        {
            const std::optional<ImRect> rect = find(label);
            EXPECT(rect.has_value());
            EXPECT(rect->Min.x >= 0.0F && rect->Max.x <= width);
            EXPECT(rect->Max.y <= fake.height);
        }
        EXPECT(find("Start")->Max.x <= find("Play")->Min.x);
        EXPECT(find("One step")->Max.x < find("Things in this scene")->Min.x);
        if (find("Faster"))
        {
            EXPECT(find("Faster")->Max.x < find("Things in this scene")->Min.x);
        }
    }
    // What has no room is in the menu: the lab, what is shown, and the camera.
    fake.width = 480.0F;
    fake.height = 700.0F;
    co_await settle();
    EXPECT(!find("Lab") && !find("Camera"));
    click("Menu");
    co_await settle();
    click("Show the lab");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Lab);
    EXPECT(shows("Known answers"));
    EXPECT(shows("All numbers"));
    click("Menu");
    co_await settle();
    click("Camera");
    co_await settle();
    EXPECT(find("Fit everything").has_value());
    key(ImGuiKey_Escape);
    click("Menu");
    co_await settle();
    click("Show the world");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::World);

    // However small it gets, and whatever is open then, it comes back whole.
    ui().select(thing("box_stack.scn", EntityKind::Body, 0));
    const std::array sizes{std::pair{1.0F, 1.0F}, std::pair{50.0F, 900.0F},
                           std::pair{900.0F, 50.0F}, std::pair{1280.0F, 720.0F}};
    for (const viewer::Tab tab : {viewer::Tab::Lab, viewer::Tab::World})
    {
        ui().show(tab);
        ui().open_scenes();
        for (const auto& [w, h] : sizes)
        {
            fake.width = w;
            fake.height = h;
            co_await frames(4);
        }
    }
    EXPECT(shown_step() == 0);
    EXPECT(ui().view().w > 600.0F);
}

// Springs: both lists, the ends as links, and no trails to switch.
Script springs()
{
    co_await settle();
    ui().select(thing("spring_tetrahedron.scn", EntityKind::Spring, 1));
    co_await settle();
    EXPECT(shows("Spring 6"));
    EXPECT(shows("Rest length"));
    EXPECT(shows("Current length"));
    EXPECT(!find("Follow")); // only a body can be followed
    click("Node 3");
    co_await settle();
    EXPECT(ui().selection() == thing("spring_tetrahedron.scn", EntityKind::Body, 2));
    EXPECT(shows("None (point mass)"));
}

// A failed step: what it says, that what is shown is still the last state, and that
// the way back is open.
Script failing_step()
{
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_T); // whatever is open then
    co_await settle();
    click("Play");
    for (int i = 0; i < 400 && !shows("failed"); ++i)
    {
        co_await settle();
    }
    EXPECT(shown_step() > 0);
    const std::uint64_t step = shown_step();
    EXPECT(shows("Step " + std::to_string(step + 1) + " failed. Invalid state. This is step " +
                 std::to_string(step) +
                 ", the last one that could be taken. Go back to an earlier moment."));
    EXPECT(!playing());
    key(ImGuiKey_Space);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_step() == step);
    click("Start");
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(!shows("failed"));
    click("One step");
    co_await settle();
    EXPECT(shown_step() == 1);
}

Script failing_at_once()
{
    co_await settle();
    click("One step");
    co_await settle();
    EXPECT(shows("Step 1 failed. Invalid state. This is step 0, the start."));
    click("Start");
    click("Play");
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(shows("Step 1 failed."));
}

// Empties a field and types into it.
void fill_in(const std::string& id, const std::string& text)
{
    click(id);
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    key(ImGuiKey_Delete);
    type(text);
}

// Types over a number of the running scene.
void set_number(const std::string& id, const std::string& text)
{
    click(id);
    for (int i = 0; i < 4; ++i)
    {
        fake.input.emplace_back([] {}); // until the field is there to be typed in
    }
    type(text);
    key(ImGuiKey_Enter);
}

// Changing the settings of the start: nothing happens to the run before they are used,
// and then it starts again with them; what is refused, and the way back.
Script editing_settings()
{
    const Id charge = thing("magnetic_helix.scn", EntityKind::Body, 0);
    const char* const modified = "Settings changed from the file";
    co_await settle();
    fake.width = 1280.0F;
    fake.height = 1500.0F; // the whole form fits
    ui().select(charge);
    key(ImGuiKey_RightBracket);
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    EXPECT(shows("As in the file"));
    EXPECT(shows("M L^3 / (Q^2 T^2)")); // of what can be changed on the way
    EXPECT(!shows(modified));
    click("One step");
    click("Start again with these"); // nothing to use
    click("Put back");
    co_await settle();
    EXPECT(shown_step() == 1);
    EXPECT(!shows("Error"));

    // An edit: the run goes on as it was, and the form says what is not used.
    click("Play");
    co_await frames(5);
    const float place = find("##Report interval (steps) ")->Min.y;
    fill_in("##Steps ", "50");
    co_await settle();
    EXPECT(find("##Report interval (steps) ")->Min.y == place); // typing moves nothing
    EXPECT(playing());
    EXPECT(shows("One change is not used yet"));
    EXPECT(shows("In this run: 2000"));
    fill_in("##Report interval (steps) ", "5");
    co_await settle();
    EXPECT(shows("2 changes are not used yet"));
    drag(ImGuiMouseButton_Left, 700.0F, 600.0F, 50.0F, 2);
    co_await settle();
    const double turned = azimuth();
    click("Start again with these");
    co_await frames(4);
    EXPECT(shown_step() == 0);
    EXPECT(!playing());
    EXPECT(shows(modified));
    EXPECT(shows("Changed from the file"));
    EXPECT(shows("In the file: 2000"));
    EXPECT(!shows("In this run"));
    EXPECT(shows("2 T a second")); // all of the view is as it was
    EXPECT(ui().selection() == charge);
    EXPECT(std::abs(azimuth() - turned) < 1e-3);
    key(ImGuiKey_Space);
    co_await frames(20);
    EXPECT(shown_step() == 50);
    EXPECT(shows(at_the_end));
    ui().show(viewer::Tab::Lab);
    co_await settle();
    click("Copy run details");
    co_await settle();
    EXPECT(clipboard.find("Steps: 50\n") != std::string::npos);
    EXPECT(clipboard.find("Modified from file: yes\nSteps: 50 (file: 2000)\n"
                          "Report interval (steps): 5 (file: 500)\nChanged by hand: nothing\n") !=
           std::string::npos);
    ui().show(viewer::Tab::World);
    // The start is that of this run, not the file's.
    click("Start");
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(shows(modified));

    // Refused: the run is not touched, and the field at fault has the focus.
    click("One step");
    fill_in("##Steps ", "-1");
    fill_in("##Fixed timestep ", "0x1");
    click("Start again with these");
    co_await settle();
    EXPECT(shows("Error: not used. A setting is not accepted."));
    EXPECT(shows("Error: Fixed timestep must be more than 0."));
    EXPECT(shows("Error: Steps must be a whole number from 0 to 100000000."));
    EXPECT(focused() == "##Fixed timestep ");
    EXPECT(shown_step() == 1);
    const float at = find("##Fixed timestep ")->Min.y;
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("0.01");
    co_await settle();
    EXPECT(find("##Fixed timestep ")->Min.y == at); // correcting it does not move it
    EXPECT(!shows("Error: Fixed timestep"));
    EXPECT(shows("Error: Steps"));
    fill_in("##Report interval (steps) ", "1");
    fill_in("##Steps ", "100000000");
    click("Start again with these");
    co_await settle();
    EXPECT(shows("Error: not used. scenario would print more than 100000 reports"));
    EXPECT(shown_step() == 1);

    // Another scene would lose the changes, also at step 0, and says so.
    click("Open the file again");
    co_await settle();
    EXPECT(shows("Open Magnetic helix and leave the current run at step 1 and the changed "
                 "settings?"));
    click("Cancel");
    click("Start");
    click("Open the file again");
    co_await settle();
    EXPECT(shows("Open Magnetic helix and leave the changed settings?"));
    click("Cancel");
    co_await settle();

    // Back to the file: the form first, and the run when it is used.
    click("Put back");
    co_await settle();
    EXPECT(!shows("Error"));
    EXPECT(shows("In this run: 50"));
    EXPECT(shows("In this run: 5"));
    EXPECT(shows(modified));
    click("Start again with these");
    co_await frames(4);
    EXPECT(!shows(modified));
    EXPECT(shows("As in the file"));
    // With nothing changed nothing is asked.
    click("Open the file again");
    co_await frames(6);
    EXPECT(!shows("leave"));
    EXPECT(fake.title == "MalloySim - Magnetic helix");

    // Edits that were never used are not taken to another scene, nor is the text of a
    // field that was being edited.
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    fill_in("##Steps ", "7");
    co_await settle();
    click("##Steps ");
    fake.dropped = {scenario_dir + "/inclined_orbits.scn"};
    co_await settle();
    EXPECT(shows("and leave the changed settings?"));
    click("Open it");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Inclined orbits");
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    EXPECT(shows("As in the file"));
    EXPECT(shows("{ 12000 }"));
}

// A limit on the command line holds for a run that starts again too, and an edit that
// is out of sight is still named.
Script limited_settings()
{
    fake.height = 2400.0F;
    co_await settle();
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    // A range is a minimum and a maximum beside each other.
    EXPECT(find("##bounds 0")->Min.y == find("##bounds 1")->Min.y);
    EXPECT(find("##bounds 2")->Min.y > find("##bounds 0")->Max.y);
    fill_in("##Steps ", "2500");
    co_await settle();
    EXPECT(shows("In this run: 3000"));
    EXPECT(!shows("Changed settings are not used yet"));
    click("Camera");
    co_await settle();
    for (const float width : std::array{800.0F, 640.0F, 480.0F, 1280.0F})
    {
        fake.width = width;
        co_await frames(4);
        EXPECT(shows("Changed settings are not used yet"));
    }
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    fill_in("##Seed ", "18446744073709551615");
    co_await settle();
    click("Start again with these");
    co_await frames(4);
    EXPECT(shows("Settings changed from the file"));
    click("Play");
    co_await frames(30);
    EXPECT(shown_step() == 7);
    EXPECT(shows(at_the_end));
}

// A gas with everything in the form changed by typing, and run to its end: the numbers
// must be those of a file that says the same.
Script a_changed_run()
{
    fake.height = 1600.0F;
    co_await settle();
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    fill_in("##Steps ", "60");
    fill_in("##Report interval (steps) ", "20");
    fill_in("##Seed ", "18446744073709551615");
    set_number("##gravity 2", "-1.5");
    set_number("##restitution 0", "0.5");
    co_await settle();
    EXPECT(shows("0 L / T^2 at the start"));
    // The rest with the keyboard: the form scrolls to what the Tab key reaches.
    fake.height = 720.0F;
    for (int i = 0; i < 80 && focused() != "##wall_temperature 0"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "##wall_temperature 0");
    key(ImGuiKey_Enter);
    co_await settle();
    type("2.5");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(focused() == "##wall_temperature 0");
    for (int i = 0; i < 80 && focused() != "Start again with these"; ++i)
    {
        key(ImGuiMod_Shift | ImGuiKey_Tab);
        co_await settle();
    }
    key(ImGuiKey_Space);
    co_await frames(4);
    EXPECT(shows("Settings changed from the file"));
    EXPECT(focused() == "Play");
    key(ImGuiKey_Space);
    while (!shows(at_the_end))
    {
        EXPECT(fake.program->frames < 5000);
        co_await settle();
    }
    EXPECT(shown_step() == 60);
    ui().show(viewer::Tab::Lab);
    co_await settle();
    click("Copy numbers");
    co_await settle();
}

// What theory says about a gas, how fast its balls are, and the numbers as a file.
Script known_answers()
{
    const std::string place = fake.dialog_path;
    const auto text_of = [](const std::string& path) {
        std::ifstream file(path, std::ios::binary);
        return std::string{std::istreambuf_iterator<char>{file}, {}};
    };
    co_await settle();
    ui().show(viewer::Tab::Lab);
    co_await settle();
    EXPECT(shows("{ Total energy }"));
    EXPECT(shows("How many balls at each speed"));
    EXPECT(shows("Known: 72 "));
    for (int i = 0; i < 3; ++i)
    {
        key(ImGuiKey_N);
    }
    co_await settle();
    // With time there is a pressure, and it is what the graph begins with.
    EXPECT(shows("{ Wall pressure, average so far }"));
    EXPECT(shows("too early to compare"));
    EXPECT(shows("Known answers"));
    EXPECT(shows("at step 3"));
    EXPECT(shows("All numbers"));
    EXPECT(!shows("with nothing changed since"));
    const ImRect bars = *find("speeds");
    mouse_to(bars.GetCenter().x, bars.GetCenter().y);
    co_await settle();
    EXPECT(shows("When settled: "));
    // So do the keys, a bar at a time.
    click_at(bars.GetCenter().x, bars.GetCenter().y);
    key(ImGuiKey_RightArrow);
    key(ImGuiKey_RightArrow);
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shows("Speed 0.113 to 0.226: "));
    // The quantities to choose from, and not what stands beside them already.
    const ImRect under = *find("graph");
    click_at(under.Min.x + 150.0F, under.Min.y - 36.0F);
    co_await settle();
    EXPECT(find("Total energy").has_value());
    EXPECT(!find("Total energy, known") && !find("Total energy, apart"));
    key(ImGuiKey_Escape);
    co_await settle();

    fake.dialog = viewer::FileDialogResult::Canceled;
    click("Save numbers");
    co_await settle();
    EXPECT(fake.suggested == "hard_sphere_gas.csv");
    fake.dialog = viewer::FileDialogResult::Chosen;
    fake.dialog_path = place + "/no/such/folder/x.csv";
    click("Save numbers");
    co_await settle();
    EXPECT(shows("The numbers could not be saved."));
    fake.dialog_path = place + ".csv";
    click("Save numbers");
    co_await settle();
    EXPECT(shows("The numbers are in "));
    EXPECT(!shows("could not be saved"));
    const std::string table = text_of(place + ".csv");
    EXPECT(table.starts_with("\"Step\",\"Time (T)\",\"Total energy (M L^2 / T^2)\""));
    EXPECT(table.find("\"Wall pressure, average so far, known (M / (L T^2))\"") !=
           std::string::npos);
    EXPECT(std::count(table.begin(), table.end(), '\n') == 5); // the names, and steps 0 to 3
    EXPECT(fake.title == "MalloySim - Hard sphere gas"); // the scene is in no other file

    // Where the system has no dialog, by typing it.
    fake.dialog = viewer::FileDialogResult::Unavailable;
    click("Save numbers");
    co_await settle();
    EXPECT(shows("Save the numbers"));
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type(place + "2");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!ui().path_open());
    EXPECT(text_of(place + "2.csv") == table);

    // Later there is enough to compare.
    const ImRect line = *find("Timeline");
    click_at(line.Min.x + line.GetWidth() * 0.4F, line.GetCenter().y);
    for (int i = 0; i < 600 && shown_step() < 1000; ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("give or take "));
    EXPECT(shows("within chance"));
}

// Two bodies: how far apart the run and the exact path are, from the last change on.
Script known_path()
{
    co_await settle();
    ui().show(viewer::Tab::Lab);
    co_await settle();
    EXPECT(shows("{ Distance between the two }"));
    EXPECT(!shows("How many balls at each speed"));
    EXPECT(shows("Apart by no more than rounding"));
    const ImRect line = *find("Timeline");
    click_at(line.Max.x - 3.0F, line.GetCenter().y);
    for (int i = 0; i < 600 && shown_step() < 11000; ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("How far apart: never more than "));
    EXPECT(shows(", with nothing changed since step 7,342"));
}

// Changing things while the scene runs: dragging and typing a number, a name, taking a
// thing away, undo and redo, the marks on the timeline, and what is refused.
Script changing_things()
{
    const Id box = thing("box_stack.scn", EntityKind::Body, 1);
    fake.height = 1200.0F;
    co_await settle();
    EXPECT(!find("Undo") || !shows("Goes back"));
    ui().select(box);
    co_await settle();
    EXPECT(shows("Mass 0.9"));
    EXPECT(find("##mass 0").has_value());
    EXPECT(!shows("at the start"));

    // Dragged while it runs: the run goes on, and it is one change.
    click("Play");
    co_await frames(20);
    EXPECT(playing());
    ImRect at = *find("##mass 0");
    mouse_to(at.GetCenter().x, at.GetCenter().y);
    mouse(ImGuiMouseButton_Left, true);
    for (int i = 1; i <= 10; ++i)
    {
        mouse_to(at.GetCenter().x + 10.0F * static_cast<float>(i), at.GetCenter().y);
    }
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(playing());
    EXPECT(shows("Mass 1.8")); // a hundredth of it for each pixel
    EXPECT(shows("0.9 M at the start"));
    const std::uint64_t later = shown_step();
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(!playing());

    // Undo goes back to just before it, and one is enough.
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows("Mass 0.9"));
    EXPECT(!shows("at the start"));
    EXPECT(shown_step() < later && shown_step() > 0);
    const std::uint64_t moment = shown_step();
    click("Redo");
    co_await settle();
    EXPECT(shows("Mass 1.8"));

    // Typed: Esc leaves it as it was, Enter takes it.
    click("##mass 0");
    co_await frames(6);
    EXPECT(ImGui::GetIO().WantTextInput);
    type("7");
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(shows("Mass 1.8"));
    EXPECT(ui().thing_open()); // Esc ended the typing and closed nothing
    set_number("##mass 0", "2.5");
    co_await settle();
    EXPECT(shows("Mass 2.5"));
    // One number of three leaves the others as they are.
    set_number("##px 2", "0.75");
    co_await settle();
    EXPECT(shows("Position (world) L\n0.08 0.04 0.75"));

    // Refused: the run is as it was, and the field says why and keeps what was typed.
    set_number("##mass 0", "-3");
    co_await settle();
    EXPECT(shows("Mass -3"));
    EXPECT(shows("Error: Mass must be above 0.") || shows("Error: Must be above 0."));
    key(ImGuiMod_Ctrl | ImGuiKey_Z); // the position, which was the last thing that changed
    co_await settle();
    EXPECT(shows("0.08 0.04 0.7\n"));
    set_number("##mass 0", "heavy");
    co_await settle();
    EXPECT(shows("Error: This is not a number."));
    set_number("##mass 0", "3");
    co_await settle();
    EXPECT(!shows("Error"));
    EXPECT(shows("Mass 3"));

    // A turn in degrees, about an axis that can be chosen first.
    set_number("##turn axis 0", "1");
    set_number("##turn axis 1", "0");
    set_number("##turn axis 2", "0");
    set_number("##turn 0", "90");
    co_await settle();
    EXPECT(!shows("Error"));
    EXPECT(shows("Turned by 90"));
    EXPECT(shows("W 0.7071 X 0.7071"));

    // A name, in the title and over the world.
    fill_in("##name", "Crate");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Crate\n"));
    EXPECT(!shows("\nBox 2"));
    EXPECT(shows("What you changed"));
    EXPECT(shows("Name Box 2 Crate"));

    // Taken away with a key, and brought back.
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(ui().selection() == no_id);
    EXPECT(!shows("Crate"));
    ui().select(box); // it is not there to be chosen
    co_await settle();
    EXPECT(ui().selection() == no_id);
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    ui().select(box);
    co_await settle();
    EXPECT(ui().selection() == box);
    EXPECT(shows("Crate\n"));

    // The timeline says what was changed where.
    mouse_to(fake.width * static_cast<float>(moment) / 5000.0F,
             find("Timeline")->GetCenter().y);
    co_await settle();
    EXPECT(shows("Changed at step "));
    EXPECT(shows("Crate: Mass"));

    // A change after going back keeps the run as it was.
    click("Start");
    co_await settle();
    ui().select(box);
    co_await settle();
    EXPECT(shows("Mass 0.9"));
    set_number("##mass 0", "4");
    co_await settle();
    EXPECT(shows("The later changes are gone from this run."));
    click("Menu");
    co_await settle();
    click("Kept copies");
    co_await settle();
    EXPECT(shows("8 changes\n"));
    EXPECT(shows(": Name Box 2 Crate"));
    click("Go back to it");
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(shows("Mass 0.9"));
    key(ImGuiKey_End);
    co_await settle();

    // Leaving the scene names what is lost.
    fake.dropped = {scenario_dir + "/inclined_orbits.scn"};
    co_await settle();
    EXPECT(shows("changes you made and the kept copies?"));
    click("Cancel");
    co_await settle();
}

// Typing into numbers one after the other, by mouse and keyboard, and turning by hand.
Script typing_numbers()
{
    const Id box = thing("box_stack.scn", EntityKind::Body, 1);
    fake.height = 1200.0F;
    ui().select(box);
    co_await settle();

    // A press on a field above hands in what was typed below it, as one below does.
    click("##px 2");
    co_await frames(6);
    type("0.9");
    click("##mass 0");
    co_await settle();
    EXPECT(shows("0.08 0.04 0.9\n"));
    co_await frames(6);
    EXPECT(ImGui::GetIO().WantTextInput);
    key(ImGuiKey_Escape);
    co_await settle();
    click("##mass 0");
    co_await frames(6);
    type("2");
    click("##px 0");
    co_await settle();
    EXPECT(shows("Mass 2\n"));
    co_await frames(6);
    key(ImGuiKey_Escape);
    co_await settle();

    // Opened again with the keyboard it has what the thing has now, all of it chosen.
    set_number("##mass 0", "2.5");
    co_await settle();
    EXPECT(shows("Mass 2.5"));
    key(ImGuiKey_Enter);
    co_await frames(6);
    EXPECT(ImGui::GetIO().WantTextInput);
    type("4");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Mass 4\n"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows("Mass 2.5"));
    key(ImGuiKey_Enter);
    co_await frames(6);
    key(ImGuiKey_Enter); // looked at, and left alone
    co_await settle();
    EXPECT(shows("Mass 2.5"));
    EXPECT(!shows("Error"));

    // Turned past nothing to the other side, it goes on in the same direction.
    const ImRect at = *find("##turn 0");
    const auto turn_by = [&](float pixels) {
        mouse_to(at.GetCenter().x, at.GetCenter().y);
        mouse(ImGuiMouseButton_Left, true);
        for (int i = 1; i <= 10; ++i)
        {
            mouse_to(at.GetCenter().x + pixels * 0.1F * static_cast<float>(i), at.GetCenter().y);
        }
        mouse(ImGuiMouseButton_Left, false);
    };
    turn_by(-40.0F);
    co_await settle();
    EXPECT(shows("Turned about (world)\n0 0 1"));
    EXPECT(shows("Turned by -20\n"));
    turn_by(60.0F);
    co_await settle();
    EXPECT(shows("Turned about (world)\n0 0 1"));
    EXPECT(shows("Turned by 10\n"));
    set_number("##turn 0", "-123.456789"); // all of it is there to be typed over
    co_await settle();
    click("##turn 0");
    co_await frames(6);
    EXPECT(shows("{ -123.456789 }"));
    key(ImGuiKey_Escape);
    co_await settle();
    set_number("##turn 0", "-10");
    co_await settle();

    // On the way to another axis there can be none. The turn waits for it and is not lost.
    set_number("##turn axis 2", "0");
    co_await settle();
    EXPECT(shows("Error: The axis must not be 0, 0, 0."));
    EXPECT(shows("Turned by -10\n"));
    set_number("##turn axis 0", "1");
    co_await settle();
    EXPECT(!shows("Error"));
    EXPECT(shows("Turned about (world)\n1 0 0"));
    EXPECT(shows("Turned by -10\n"));
    mouse_to(find("Undo")->GetCenter().x, find("Undo")->GetCenter().y);
    co_await frames(60); // until its tooltip comes
    EXPECT(shows("turned -10 degrees about 1, 0, 0. Goes back to step 0"));

    // A name that is refused, and one that was there before.
    fill_in("##name", std::string(201, 'x'));
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Error"));
    fill_in("##name", "");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!shows("Error"));

    // A name that was taken back does not come back by looking at it.
    fill_in("##name", "Crate");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Crate\n"));
    set_number("##mass 0", "-1");
    co_await settle();
    EXPECT(shows("Error"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(!shows("Crate"));
    click("##name");
    co_await frames(3);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!shows("Crate"));
}

// Gravity changed on the way, and what the copied details say of it.
Script changing_gravity()
{
    fake.height = 1400.0F;
    co_await settle();
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    for (int i = 0; i < 10; ++i)
    {
        click("One step");
    }
    co_await settle();
    EXPECT(shown_step() == 10);
    set_number("##gravity 2", "-1.62");
    co_await settle();
    EXPECT(shows("0, 0, -4 L / T^2 at the start"));
    EXPECT(shown_step() == 10);
    set_number("##friction 0", "-1");
    co_await settle();
    EXPECT(shows("Error: Friction coefficient must be"));
    for (int i = 0; i < 10; ++i)
    {
        click("One step");
    }
    ui().show(viewer::Tab::Lab);
    co_await settle();
    EXPECT(shows("changed by hand once"));
    click("Copy run details");
    co_await settle();
    EXPECT(clipboard.find("Changed by hand: once\nStep 10: Gravity (world)") !=
           std::string::npos);
    click("Copy numbers");
    co_await settle();
}

// What "Copy numbers" gives of a world that no viewer code has touched.
template <typename World>
std::string numbers_of(const World& world)
{
    namespace run_layer = malloy::scenario;
    std::string out = "Step " + std::to_string(world.tick_count()) + '\n' +
                      run_layer::copy_text(run_layer::quantities(run_layer::readout(world)));
    if constexpr (std::is_same_v<World, malloy::particles::ParticleWorld3D>)
    {
        out += run_layer::copy_text(run_layer::wall_impulses(world));
    }
    return out;
}
} // namespace

// Where a handle of the tool is, in the window.
ImVec2 handle(malloy::view3d::Handle part, std::size_t point)
{
    for (const malloy::view3d::HandleShape& shape : ui().tool_marks().handles)
    {
        if (shape.part == part && point < shape.points.size())
        {
            const viewer::Rect& r = ui().view();
            const malloy::math::Vec2& at = shape.points[point];
            return ImVec2(r.x + static_cast<float>(at.x + 1.0) * 0.5F * r.w,
                          r.y + static_cast<float>(1.0 - at.y) * 0.5F * r.h);
        }
    }
    report() << "there is no such handle\n";
    fake.failed = true;
    return ImVec2(0.0F, 0.0F);
}

// Move, turn, throw and size with the mouse: the tools, what a drag does and shows, that time
// holds meanwhile, and the ways out of it.
Script tools_of_the_world()
{
    using malloy::view3d::Handle;
    using viewer::Tool;
    const Id box = thing("box_stack.scn", EntityKind::Body, 0);
    co_await settle();
    EXPECT(ui().tool() == Tool::Select);
    click("Move");
    co_await settle();
    EXPECT(ui().tool() == Tool::Move);
    EXPECT(shows("Click a thing to move it"));
    EXPECT(ui().tool_marks().handles.empty());
    ui().select(box);
    co_await settle();
    EXPECT(ui().tool_marks().handles.size() == 4);
    EXPECT(shows("Drag an arrow, or the ring in the middle"));

    // Up while the run plays: it holds, shows where the box would be, and goes on with it
    // there. The camera stays where it was.
    click("Play");
    co_await frames(12);
    EXPECT(playing());
    ImVec2 at = handle(Handle::Z, 1);
    const double from = azimuth();
    mouse_to(at.x, at.y);
    mouse(ImGuiMouseButton_Left, true);
    co_await frames(3);
    EXPECT(ui().on_handle());
    const std::uint64_t held = shown_step();
    mouse_to(at.x, at.y - 30.0F);
    mouse_to(at.x, at.y - 60.0F);
    co_await frames(20);
    EXPECT(shown_step() == held);
    EXPECT(shows("z = 1."));
    EXPECT(shows("Time holds while you have it"));
    EXPECT(ui().tool_marks().held == Handle::Z);
    key(ImGuiKey_Space); // nothing else happens under a hand
    key(ImGuiKey_6);
    key(ImGuiKey_Delete);
    fake.input.emplace_back([] { ImGui::GetIO().AddMouseWheelEvent(0.0F, 3.0F); });
    co_await frames(4);
    EXPECT(shown_step() == held);
    EXPECT(ui().on_handle());
    mouse(ImGuiMouseButton_Left, false);
    co_await frames(6);
    EXPECT(!ui().on_handle());
    EXPECT(playing());
    EXPECT(shown_step() > held && shown_step() < held + 120);
    EXPECT(azimuth() == from);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(ui().selection() == box);
    ui().show(viewer::Tab::Lab);
    co_await settle();
    click("Copy run details");
    co_await settle();
    EXPECT(clipboard.find("Changed by hand: once\nStep " + std::to_string(held) + ": ") !=
           std::string::npos);
    ui().show(viewer::Tab::World);
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shown_step() == held);

    // Esc puts it back, and the rest of that press turns no camera and selects nothing.
    key(ImGuiKey_F);
    co_await settle();
    at = handle(Handle::Free, 0);
    mouse_to(at.x - 5.0F, at.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(at.x + 60.0F, at.y + 20.0F);
    co_await frames(4);
    EXPECT(ui().on_handle());
    EXPECT(shows(" L"));
    key(ImGuiKey_Escape);
    co_await frames(3);
    EXPECT(!ui().on_handle());
    const double still = azimuth();
    mouse_to(at.x + 160.0F, at.y + 20.0F);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(std::abs(azimuth() - still) < 1e-9);
    EXPECT(ui().selection() == box);
    EXPECT(ui().tool() == Tool::Move);

    // What is not letting go makes no change either: the Tab key, a window that loses the
    // mouse, and a file that is dropped on it, whose question comes up.
    for (int way = 0; way < 3; ++way)
    {
        at = handle(Handle::Z, 1);
        mouse_to(at.x, at.y);
        mouse(ImGuiMouseButton_Left, true);
        mouse_to(at.x, at.y - 40.0F);
        co_await frames(3);
        EXPECT(ui().on_handle());
        if (way == 0)
        {
            key(ImGuiKey_Tab);
        }
        else if (way == 1)
        {
            fake.input.emplace_back([] { ImGui::GetIO().AddFocusEvent(false); });
            fake.input.emplace_back([] { ImGui::GetIO().AddFocusEvent(true); });
        }
        else
        {
            fake.dropped.push_back(scenario_dir + "/box_drop.scn");
        }
        co_await frames(4);
        EXPECT(!ui().on_handle());
        if (way == 2)
        {
            EXPECT(shows("Open Box drop and leave"));
            click("Cancel");
        }
        mouse(ImGuiMouseButton_Left, false);
        co_await settle();
        EXPECT(ui().selection() == box);
        EXPECT(shows("0.16 0.08 1.05"));
    }
    // And taken in the same moment as Undo, it lets go like any other.
    at = handle(Handle::Z, 1);
    mouse_to(at.x, at.y);
    fake.input.emplace_back([] {
        ImGuiIO& io = ImGui::GetIO();
        io.AddKeyEvent(ImGuiMod_Ctrl, true);
        io.AddKeyEvent(ImGuiKey_Z, true);
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    });
    fake.input.emplace_back([] {
        ImGuiIO& io = ImGui::GetIO();
        io.AddKeyEvent(ImGuiKey_Z, false);
        io.AddKeyEvent(ImGuiMod_Ctrl, false);
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    });
    co_await settle();
    const std::uint64_t stood = shown_step();
    key(ImGuiKey_Space);
    co_await frames(5);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shown_step() > stood);
    click("Start");
    co_await settle();

    // A press beside the handles moves the view as it always does.
    drag(ImGuiMouseButton_Left, ui().view().x + 60.0F, ui().view().y + 300.0F, 50.0F, 2);
    co_await settle();
    EXPECT(std::abs(azimuth() - still) > 1.0);

    // Turning, with Shift in steps of 15 degrees.
    key(ImGuiKey_7);
    co_await settle();
    EXPECT(ui().tool() == Tool::Turn);
    EXPECT(ui().tool_marks().handles.size() == 3);
    at = handle(Handle::Z, 12);
    const ImVec2 to = handle(Handle::Z, 16);
    mouse_to(at.x, at.y);
    mouse(ImGuiMouseButton_Left, true);
    fake.input.emplace_back([] { ImGui::GetIO().AddKeyEvent(ImGuiMod_Shift, true); });
    mouse_to(to.x, to.y);
    co_await frames(3);
    EXPECT(shows("30 degrees"));
    mouse(ImGuiMouseButton_Left, false);
    fake.input.emplace_back([] { ImGui::GetIO().AddKeyEvent(ImGuiMod_Shift, false); });
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(shows("30"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();

    // A throw: a box at rest has only the ring, and then an arrow.
    key(ImGuiKey_R);
    key(ImGuiKey_8);
    co_await settle();
    EXPECT(shows("Drag the ring to throw it"));
    at = handle(Handle::Free, 0);
    mouse_to(at.x - 9.0F, at.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(at.x + 80.0F, at.y - 40.0F);
    co_await frames(4);
    // The rows under the fields are of the throw as well.
    EXPECT(!ui().tool_marks().words.empty());
    EXPECT(shows("Speed " + ui().tool_marks().words));
    EXPECT(shows("Time holds while you aim"));
    EXPECT(!ui().tool_marks().path.empty());
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(shows("Drag the end of the arrow"));
    EXPECT(!shows("Time holds"));
    EXPECT(!ui().tool_marks().path.empty());
    key(ImGuiKey_Space); // it goes at once
    co_await frames(10);
    EXPECT(shown_step() > 0);
    EXPECT(ui().tool_marks().path.empty());

    // Larger: a square pulls its side, and its size and its place are one step to undo.
    key(ImGuiKey_R);
    click("Size");
    co_await settle();
    EXPECT(ui().tool() == Tool::Size);
    EXPECT(ui().tool_marks().handles.size() == 4);
    EXPECT(shows("Drag a square to pull that side, or the ring for all of it. Its mass stays"));
    const std::string as_it_is = "0.4 0.3 0.15"; // half-widths
    EXPECT(shows(as_it_is));
    at = handle(Handle::Z, 1);
    mouse_to(at.x, at.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(at.x, at.y - 40.0F);
    co_await frames(4);
    EXPECT(ui().tool_marks().held == Handle::Z);
    EXPECT(shows(" L across"));
    EXPECT(shows("Time holds while you have it"));
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(!shows(as_it_is) && shows("0.4 0.3 0."));
    EXPECT(!shows("0.16 0.08 1.05")); // its middle went up with it
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows(as_it_is) && shows("0.16 0.08 1.05"));
    at = handle(Handle::Free, 0); // and the ring all of it
    mouse_to(at.x - 9.0F, at.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(at.x + 30.0F, at.y - 30.0F);
    co_await frames(4);
    EXPECT(ui().tool_marks().held == Handle::Free);
    EXPECT(shows(" by "));
    EXPECT(!shows(as_it_is));
    key(ImGuiKey_Escape);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(shows(as_it_is) && shows("0.16 0.08 1.05"));
    key(ImGuiKey_5);
    co_await settle();
    EXPECT(ui().tool() == Tool::Select);
    key(ImGuiKey_9);
    co_await settle();
    EXPECT(ui().tool() == Tool::Size);
    ui().select(thing("box_stack.scn", EntityKind::Plane, 0));
    co_await settle();
    EXPECT(ui().tool_marks().handles.empty());
    ui().select(box);
    co_await settle();

    // Esc: the drawer's own first, then the tool, then the selection.
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().tool() == Tool::Select);
    EXPECT(ui().selection() == box);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().selection() == no_id);

    // In a small window the tools are in the menu.
    fake.width = 560.0F;
    fake.height = 860.0F; // all of it in sight
    co_await settle();
    EXPECT(!find("Move"));
    click("Menu");
    co_await settle();
    click("Throw");
    co_await settle();
    EXPECT(ui().tool() == Tool::Throw);
}

// A thing that is hidden is not drawn and cannot be clicked, and the run goes on with it.
Script hiding()
{
    const Id box = thing("box_stack.scn", EntityKind::Body, 1);
    co_await settle();
    const viewer::Rect whole = ui().view();
    const ImVec2 middle(whole.x + whole.w * 0.5F, whole.y + whole.h * 0.58F);
    const std::size_t all = fake.corners;
    click("Things in this scene");
    co_await settle();
    EXPECT(!shows("hidden"));
    const ImRect rows = *find("rows");
    const float row = 26.0F; // a heading, and then the boxes
    const float eyes = rows.Max.x - 14.0F;
    click_at(eyes, rows.Min.y + row * 2.5F);
    co_await settle();
    EXPECT(ui().hidden() == std::set<Id>{box});
    EXPECT(ui().selection() == no_id); // the eye is not the row
    EXPECT(fake.corners < all && fake.corners > 0);
    EXPECT(shows("1 thing is hidden"));
    EXPECT(!shows("Not saved")); // no change of the scene
    key(ImGuiKey_Escape);
    co_await settle();
    click_at(middle.x, middle.y);
    co_await settle();
    EXPECT(ui().selection() != box);

    // From the list it can still be picked, and its button and key draw it again.
    ui().select(box);
    co_await settle();
    click("Move");
    co_await settle();
    EXPECT(ui().tool_marks().handles.empty());
    EXPECT(shows("That is hidden. Show it first (H)"));
    click("Show");
    co_await settle();
    EXPECT(ui().hidden().empty());
    EXPECT(ui().tool_marks().handles.size() == 4);
    EXPECT(fake.corners >= all); // and its outline
    EXPECT(!shows("hidden"));
    key(ImGuiKey_H);
    co_await settle();
    EXPECT(ui().hidden().contains(box));
    EXPECT(find("Show").has_value() && !find("Hide").has_value());

    // All of them, and the scene runs as it would.
    ui().select(thing("box_stack.scn", EntityKind::Plane, 0));
    key(ImGuiKey_H);
    co_await settle();
    EXPECT(shows("2 things are hidden"));
    key(ImGuiKey_Space);
    co_await frames(30);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shown_step() > 0);
    EXPECT(ui().hidden().size() == 2);
    click("What is shown");
    co_await settle();
    click("Show the 2 hidden things");
    co_await settle();
    EXPECT(ui().hidden().empty());
    key(ImGuiKey_Escape);

    // One that is deleted is not counted, and comes back as it was.
    ui().select(box);
    key(ImGuiKey_H);
    co_await settle();
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(!shows("hidden"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows("1 thing is hidden"));

    // Another scene has things of its own.
    fake.dropped.push_back(scenario_dir + "/box_drop.scn");
    co_await settle();
    EXPECT(shows("Open Box drop and leave"));
    click("Open it");
    co_await frames(6);
    EXPECT(ui().hidden().empty());
}

// Somebody who walks where Neptune is: the mark in the world, in the list and among the
// numbers, and that it goes when the run is taken back or they are put nearer.
Script too_far_out()
{
    const std::string said = "so far from 0, 0, 0 that small moves do not come out right";
    const std::string legend = "Triangle: too far out to be calculated well";
    co_await settle();
    EXPECT(!shows(legend));
    EXPECT(fake.amber == 0);
    key(ImGuiKey_Space);
    co_await frames(60);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shown_step() > 20);
    EXPECT(shows(legend));
    EXPECT(!shows(said)); // nothing comes up by itself
    const std::size_t triangle = fake.amber; // at its name, and nothing else is amber
    EXPECT(triangle > 0);
    click("What is shown");
    co_await settle();
    click("Names"); // off: a mark stays
    co_await settle();
    EXPECT(!ui().names() && fake.amber == triangle);
    click("Names");
    key(ImGuiKey_Escape);
    click("Things in this scene");
    co_await settle();
    EXPECT(fake.amber == 2 * triangle); // and one in the list
    const ImRect rows = *find("rows");
    mouse_to(rows.Min.x + 30.0F, rows.Min.y + 26.0F * 1.5F); // the first, under its heading
    co_await frames(60);
    EXPECT(shows("Body 1 has lost up to ") && shows(said)); // at the pointer
    mouse_to(rows.Min.x + 30.0F, rows.Min.y + 26.0F * 2.5F);
    co_await frames(60);
    EXPECT(!shows(said)); // the second one stands still, and lost nothing
    key(ImGuiKey_Escape);
    co_await settle();

    const malloy::scenario::LoadResult loaded =
        malloy::scenario::load_scenario_file(fake.program->options.path);
    const Id walker = viewer::Playback::begin(loaded.scenario, std::nullopt, 0.0)
                          .run->worlds()
                          .at({EntityKind::Body, 0});
    ui().select(walker);
    co_await settle();
    EXPECT(shows("Body 1 has lost up to ") && shows(said));
    const std::uint64_t marked = shown_step();
    const std::size_t sentence = fake.amber - triangle;
    EXPECT(sentence > 0);
    key(ImGuiKey_6); // the handles are where its name was, and the mark is beside them
    co_await settle();
    EXPECT(!ui().tool_marks().handles.empty());
    EXPECT(fake.amber == triangle + sentence);
    key(ImGuiKey_5);
    co_await settle();

    // Nearer: the mark is taken off, and Undo brings it back.
    set_number("##px 0", "3");
    co_await settle();
    EXPECT(shown_step() == marked);
    EXPECT(!shows(said) && !shows(legend));
    EXPECT(fake.amber != triangle + sentence);
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows(said) && shows(legend));
    key(ImGuiKey_H); // the sentence stays with the thing, and the line goes with its mark
    co_await settle();
    EXPECT(shows(said) && !shows(legend));
    key(ImGuiKey_H);
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(!shows(said) && !shows(legend));
}

// The lines and balls of the others stay as they were when one of them is hidden, and what
// can be switched stays too.
Script hiding_in_space()
{
    using viewer::Ribbon;
    fake.full_look = true;
    co_await settle();
    key(ImGuiKey_Space);
    co_await frames(200);
    key(ImGuiKey_Space);
    key(ImGuiKey_A); // the view stays
    co_await settle();
    const auto same = [](const Ribbon& a, const Ribbon& b) {
        return std::equal(a.parts.begin(), a.parts.end(), b.parts.begin(), b.parts.end(),
                          [](const Ribbon::Part& p, const Ribbon::Part& q) {
                              return std::abs(p.at.x - q.at.x) < 1e-4F &&
                                     std::abs(p.at.y - q.at.y) < 1e-4F &&
                                     std::abs(p.at.z - q.at.z) < 1e-4F;
                          });
    };
    const std::vector<Ribbon> all = fake.world.value().ribbons;
    EXPECT(all.size() == 3 && fake.world->balls.size() == 3);
    for (std::size_t i = 0; i < 3; ++i)
    {
        ui().select(thing("inclined_orbits.scn", EntityKind::Body, i));
        key(ImGuiKey_H);
        co_await settle();
        EXPECT(fake.world->balls.size() == 2);
        const std::vector<Ribbon>& left = fake.world->ribbons;
        EXPECT(left.size() == 2);
        EXPECT(same(left[0], all[i == 0 ? 1 : 0]) && same(left[1], all[i == 2 ? 1 : 2]));
        key(ImGuiKey_H);
        co_await settle();
        EXPECT(fake.world->ribbons.size() == 3);
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        ui().select(thing("inclined_orbits.scn", EntityKind::Body, i));
        key(ImGuiKey_H);
        co_await settle();
    }
    EXPECT(fake.world->balls.empty() && fake.world->ribbons.empty());
    EXPECT(shows("3 things are hidden"));
    click("What is shown");
    co_await settle();
    EXPECT(find("True size").has_value());
    key(ImGuiKey_Escape);

    // Said in every layout that has room for a line, with the rest of the legend or without.
    for (const viewer::Tab tab : {viewer::Tab::World, viewer::Tab::Build, viewer::Tab::Lab,
                                  viewer::Tab::Script, viewer::Tab::Nodes})
    {
        for (const float w : {1280.0F, 1000.0F, 700.0F})
        {
            fake.width = w;
            ui().show(tab);
            co_await frames(4);
            EXPECT(ui().view().w < 200.0F || ui().view().h < 200.0F ||
                   shows("3 things are hidden"));
        }
    }
}

// A thing of a kept copy is not hidden because another one had its number.
Script hiding_in_two_runs()
{
    co_await settle();
    const Id first = thing("box_stack.scn", EntityKind::Body, 0);
    ui().select(first);
    key(ImGuiKey_H);
    click("Add");
    co_await frames(12);
    click("Ball");
    co_await settle();
    key(ImGuiKey_N);
    co_await settle();
    click("Ball"); // the later change, which goes into the copy
    co_await settle();
    click("Start");
    co_await settle();
    click("Small box");
    co_await settle();
    click("Small box");
    co_await settle();
    const Id second = ui().selection();
    key(ImGuiKey_H);
    co_await settle();
    EXPECT(ui().hidden() == std::set<Id>({first, second}));
    click("Menu");
    co_await settle();
    click("Kept copies");
    co_await settle();
    click("Go back to it");
    co_await settle();
    EXPECT(ui().hidden() == std::set<Id>{first}); // the same thing in both
    click("Ball");
    co_await settle();
    EXPECT(ui().selection() != no_id && !ui().hidden().contains(ui().selection()));
}

// Springs keep their colors, and a thing that is dropped lands on a floor that is hidden.
Script hiding_a_spring()
{
    fake.full_look = true;
    co_await settle();
    ui().select(thing("spring_tetrahedron.scn", EntityKind::Body, 0));
    co_await settle();
    set_number("##mass 0", "4");
    const auto colors = [] {
        std::vector<int> out;
        for (const viewer::Ribbon& r : fake.world.value().ribbons)
        {
            out.push_back((r.color.r << 16) | (r.color.g << 8) | r.color.b);
        }
        return out;
    };
    co_await settle();
    click("Play");
    co_await frames(30);
    click("Pause");
    co_await settle();
    const std::vector<int> all = colors();
    EXPECT(all.size() > 2);
    const std::set<int> kinds(all.begin(), all.end());
    EXPECT(kinds.size() > 1); // they are not all as far stretched
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        ui().select(thing("spring_tetrahedron.scn", EntityKind::Spring, i));
        key(ImGuiKey_H);
        co_await settle();
        std::vector<int> rest = all;
        rest.erase(rest.begin() + static_cast<std::ptrdiff_t>(i));
        EXPECT(colors() == rest);
        key(ImGuiKey_H);
        co_await settle();
    }
}

Script hiding_the_floor()
{
    co_await settle();
    ui().select(no_id);
    for (std::size_t i = 0; i < 3; ++i) // where the boxes are, the floor behind them is seen
    {
        ui().select(thing("box_stack.scn", EntityKind::Body, i));
        key(ImGuiKey_H);
        co_await settle();
    }
    click("Add");
    co_await frames(12);
    for (int i = 0; i < 2; ++i)
    {
        ui().select(no_id);
        co_await settle();
        const ImVec2 ball = find("Ball")->GetCenter();
        mouse_to(ball.x, ball.y);
        mouse(ImGuiMouseButton_Left, true);
        mouse_to(ball.x + 10, ball.y - 10);
        const viewer::Rect& r = ui().view();
        mouse_to(r.x + r.w * 0.5F, r.y + r.h * 0.42F);
        co_await settle();
        mouse(ImGuiMouseButton_Left, false);
        co_await settle();
        EXPECT(shows(" 0.45\nTurned about (world)")); // its middle as high as its radius
        click("Undo");
        ui().select(thing("box_stack.scn", EntityKind::Plane, 0));
        key(ImGuiKey_H);
        co_await settle();
    }
}

// Where nothing is solid, nothing can be turned.
Script tools_in_space()
{
    using viewer::Tool;
    co_await settle();
    click("Turn");
    key(ImGuiKey_7);
    co_await settle();
    EXPECT(ui().tool() == Tool::Select);
    click("Size");
    key(ImGuiKey_9);
    co_await settle();
    EXPECT(ui().tool() == Tool::Select);
    key(ImGuiKey_8);
    co_await settle();
    EXPECT(ui().tool() == Tool::Throw);
    ui().select(thing("inclined_orbits.scn", EntityKind::Body, 1));
    co_await settle();
    EXPECT(!ui().tool_marks().path.empty());
    click("Menu");
    co_await settle();
    click("Scenes");
    co_await frames(4);
    key(ImGuiKey_Enter);
    co_await frames(8);
    EXPECT(ui().selection() == no_id);
    EXPECT(ui().tool() == Tool::Select);
}

// The shelf: by mouse and by keyboard, a click and a drag.
Script adding()
{
    co_await settle();
    const Id first = thing("box_stack.scn", EntityKind::Body, 0);
    EXPECT(!ui().shelf_open());
    EXPECT(fake.stills.empty()); // nothing is made before it is needed
    click("Add");
    co_await frames(12);
    EXPECT(ui().shelf_open());
    EXPECT(shows("Things for a workshop"));
    for (const char* const name : {"Box", "Small box", "Ball", "Heavy ball", "Plank", "Tower",
                                   "Floor", "Slope", "Wall"})
    {
        EXPECT(find(name).has_value());
    }
    EXPECT(fake.stills.size() == 9);
    const double away = eye_distance();

    // A click puts one on what stands in the middle, and its numbers are there at once.
    click("Box");
    co_await settle();
    const Id box = ui().selection();
    EXPECT(box != no_id && box != first);
    EXPECT(ui().thing_open());
    EXPECT(ui().shelf_open());
    EXPECT(shows("Not saved"));
    EXPECT(!playing());
    EXPECT(shows("Position (world)"));
    EXPECT(eye_distance() > away); // and all of it is in view
    click("Undo");
    co_await settle();
    EXPECT(ui().selection() == no_id);
    EXPECT(!shows("Not saved"));

    // One kind alone, and what is looked for.
    click("Ground");
    co_await settle();
    EXPECT(!find("Box").has_value() && find("Wall").has_value());
    click("Find a thing to add");
    co_await settle();
    type("heavy");
    co_await settle();
    EXPECT(find("Heavy ball").has_value() && !find("Wall").has_value());
    EXPECT(ui().selection() == no_id); // the letters are no keys
    type("x");
    co_await settle();
    EXPECT(shows("Nothing here is called \"heavyx\"."));
    click("Find a thing to add");
    co_await settle();
    EXPECT(find("Box").has_value() && find("Wall").has_value());

    // A drag: the thing hangs at the pointer, and goes where it is let go of.
    const ImVec2 ball = find("Ball")->GetCenter();
    mouse_to(ball.x, ball.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(ball.x + 10, ball.y - 10);
    co_await settle();
    EXPECT(ui().carries());
    mouse_to(300, 250);
    co_await settle();
    EXPECT(ui().selection() == no_id);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(!ui().carries());
    const Id dropped = ui().selection();
    EXPECT(dropped != no_id);
    EXPECT(shows("Ball"));
    // Esc takes it back while it is on its way, and it stays so until the button is up.
    mouse_to(ball.x, ball.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(400, 200);
    co_await settle();
    EXPECT(ui().carries());
    key(ImGuiKey_Escape);
    mouse_to(420, 210);
    co_await settle();
    EXPECT(!ui().carries());
    EXPECT(ui().shelf_open());
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(ui().selection() == dropped);
    // And let go of over the shelf it goes nowhere.
    mouse_to(ball.x, ball.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(ball.x + 120, ball.y);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(ui().selection() == dropped);
    EXPECT(!ui().carries());

    // The wheel over the shelf moves the shelf and not the world.
    const double before = eye_distance();
    fake.input.emplace_back([] { ImGui::GetIO().AddMouseWheelEvent(0.0F, -1.0F); });
    co_await settle();
    EXPECT(std::abs(eye_distance() - before) < 1e-9);

    // By keyboard: open it, choose, add, close it.
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().shelf_open());
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await settle();
    EXPECT(ui().shelf_open());
    EXPECT(focused() == "Box");
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(focused() == "Small box");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().selection() != dropped);
    EXPECT(shows("Small box"));
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() != "Small box");
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await settle();
    EXPECT(!ui().shelf_open());

    // In the lab it leads back to the world.
    click("Lab");
    co_await settle();
    click("Add");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::World);
    EXPECT(ui().shelf_open());
    EXPECT(fake.stills.size() == 9); // the same pictures
    // The keys speak of the shelf that is seen: in the lab there is none to close.
    EXPECT(ui().selection() != no_id);
    click("Lab");
    co_await settle();
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::World && ui().shelf_open());
    EXPECT(find("Box").has_value());
    click("Lab");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().selection() == no_id);
    click("World");
    co_await settle();
    EXPECT(find("Box").has_value());
    // Another look, or another size of everything, has pictures of its own.
    fake.full_look = true;
    co_await frames(12);
    EXPECT(fake.stills.size() == 9);
    EXPECT(fake.still_worlds == 9);
    fake.scale = 1.5F;
    co_await frames(14);
    EXPECT(fake.stills.size() == 9);
    EXPECT(fake.still_worlds == 18);
    EXPECT(fake.stale == 0);
}

// In a small window the numbers of a new thing would hide the shelf, and a smaller one has
// Add in its menu.
Script adding_in_a_small_window()
{
    fake.width = 620;
    fake.height = 500;
    co_await settle();
    click("Add");
    co_await settle();
    EXPECT(ui().shelf_open());
    click("Box");
    co_await settle();
    EXPECT(ui().selection() != no_id);
    EXPECT(!ui().thing_open());
    EXPECT(find("Small box").has_value());
    key(ImGuiKey_Escape);
    fake.width = 480;
    fake.height = 360;
    co_await settle();
    if (!find("Add"))
    {
        click("Menu");
        co_await settle();
    }
    click("Add");
    co_await settle();
    EXPECT(ui().shelf_open());
    EXPECT(find("Box").has_value());
    // Where there is no height for it, a line says so.
    key(ImGuiKey_Escape);
    fake.height = 190;
    co_await settle();
    if (!find("Add"))
    {
        click("Menu");
        co_await settle();
    }
    click("Add");
    co_await settle();
    EXPECT(!ui().shelf_open());
    EXPECT(shows("The window is too low for the things to add."));
}

// A body that is added while the run goes on takes its round path from then on.
Script adding_in_space()
{
    fake.full_look = true;
    co_await settle();
    key(ImGuiKey_Space);
    co_await frames(30);
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await frames(10);
    EXPECT(shows("Things for space"));
    EXPECT(playing());
    EXPECT(fake.world->balls.size() == 3);
    click("Ringed giant");
    co_await settle();
    EXPECT(playing());
    const Id giant = ui().selection();
    EXPECT(fake.world->balls.size() == 4);
    EXPECT(fake.world->balls[3].surface == viewer::Surface::Giant);
    click("Moon"); // round the giant, which is the selected one
    co_await settle();
    EXPECT(ui().selection() != giant);
    EXPECT(fake.world->balls[4].surface == viewer::Surface::Rock);
    co_await frames(60);
    EXPECT(playing());
    const auto& moon = fake.world->balls[4].at;
    const auto& beside = fake.world->balls[3].at;
    EXPECT(std::hypot(moon.x - beside.x, moon.y - beside.y, moon.z - beside.z) < 0.3F);
}

// A car from the shelf stands on the road, and says what about it is a guess.
Script adding_to_a_road()
{
    co_await settle();
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await frames(18);
    EXPECT(shows("Things for a road"));
    EXPECT(fake.stills.size() == 13);
    const Id before = ui().selection();
    click("2007 Ford Focus 2.0");
    co_await settle();
    EXPECT(ui().selection() != before);
    EXPECT(shows("2007 Ford Focus 2.0"));
    EXPECT(shows("1360.78 kg") || shows("1360.78"));
    click("Road");
    co_await settle();
    click("Uphill");
    co_await settle();
    EXPECT(shows("Grade"));
}

// What was changed is in no file until it is saved, and nobody loses it by leaving.
Script saving()
{
    const std::string place = fake.dialog_path; // where main() wants it
    const std::string second = place + "2.mscene";
    const auto box = [](std::size_t i) { return thing("box_stack.scn", EntityKind::Body, i); };
    co_await settle();
    EXPECT(!shows("Not saved"));
    ui().select(box(2));
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(shows("Not saved"));

    // A scenario file cannot hold a change, so it goes into a new file.
    fake.dialog = viewer::FileDialogResult::Canceled;
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(fake.dialogs == 1);
    EXPECT(fake.suggested == "box_stack.mscene");
    EXPECT(shows("Not saved"));

    // Quitting asks, and Esc is no.
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    EXPECT(shows("Quit and leave the change you made?"));
    EXPECT(focused() == "Cancel");
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().asks_to_quit());

    // A place that cannot be written to says so and changes nothing.
    fake.dialog = viewer::FileDialogResult::Chosen;
    fake.dialog_path = place + "/no/such/folder/x.mscene";
    click("Save");
    co_await settle();
    EXPECT(shows("The scene could not be saved."));
    EXPECT(shows("Not saved"));

    // The same where it was to be saved first: the question stays, and says why.
    key(ImGuiMod_Ctrl | ImGuiKey_N);
    co_await settle();
    click("Start with Space");
    co_await settle();
    EXPECT(shows("Begin a new scene and leave "));
    click("Save first");
    co_await settle();
    EXPECT(shows("Begin a new scene and leave "));
    EXPECT(shows("Error: The scene could not be saved."));
    click("Cancel");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().start_shown());

    // Another scene asks too. Saving first goes on to it, and with no system dialog there
    // is a field for the path.
    fake.dialog = viewer::FileDialogResult::Unavailable;
    fake.dropped = {scenario_dir + "/magnetic_helix.scn"};
    co_await settle();
    EXPECT(shows("Open Magnetic helix and leave "));
    click("Save first");
    co_await settle();
    EXPECT(ui().path_open());
    EXPECT(shows("Type or paste where to put it"));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().path_open());
    EXPECT(shows("Open Magnetic helix and leave ")); // the question is still there
    click("Save first");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type(second.substr(0, second.size() - 7)); // the ending is added
    key(ImGuiKey_Enter);
    co_await frames(8);
    EXPECT(fake.title == "MalloySim - Magnetic helix");

    // It is there as it was left, with its change, and nothing to save.
    ui().request(second);
    co_await frames(8);
    EXPECT(fake.title == "MalloySim - Kept2");
    EXPECT(!shows("Not saved"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows("Not saved")); // taking it back is a change as well
    key(ImGuiMod_Ctrl | ImGuiKey_Y);
    co_await settle();
    EXPECT(!shows("Not saved"));

    // Now it has a file that holds everything, and Ctrl+S asks for nothing.
    const int asked = fake.dialogs;
    key(ImGuiKey_N);
    ui().select(box(0));
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(shows("Not saved"));
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(fake.dialogs == asked);
    EXPECT(!shows("Not saved"));
    EXPECT(shows("Saved as "));

    // As a new file, over one that is there, only after a word about it.
    key(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_S);
    co_await settle();
    EXPECT(ui().path_open());
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type(second);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("There is a file with this name."));
    click("Replace");
    co_await settle();
    EXPECT(!ui().path_open());
    EXPECT(shows("Saved as "));

    // Opened again it stands where it was.
    ui().request(second);
    co_await frames(8);
    EXPECT(shown_step() == 1);

    // And saving first, when the program is left, ends it.
    ui().select(box(1));
    key(ImGuiKey_Delete);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    click("Save first");
    co_await frames(6);
    EXPECT(false); // the program has ended by now
}

// Nothing that comes in between may leave a question that cannot be answered, or lose what
// was just saved.
Script saving_in_between()
{
    const std::string place = fake.dialog_path;
    fake.dialog = viewer::FileDialogResult::Unavailable;
    const std::string other = scenario_dir + "/magnetic_helix.scn";
    const std::string road = place + "_road.mscene";
    co_await settle();
    ui().select(thing("box_stack.scn", EntityKind::Body, 2));
    key(ImGuiKey_Delete);
    co_await settle();

    // Help and the field for a path make room for the question.
    key(ImGuiKey_F1);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    EXPECT(shows("Quit and leave the change you made?"));
    click("Cancel");
    co_await settle();
    EXPECT(!ui().asks_to_quit() && !shows("Getting started"));
    key(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_S);
    co_await settle();
    EXPECT(ui().path_open());
    EXPECT(!ui().may_close()); // the window's own button
    co_await settle();
    EXPECT(!ui().path_open());
    click("Cancel");
    co_await settle();
    EXPECT(!ui().asks_to_quit());

    // A file that is dropped while the path for saving is asked for.
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    click("Save first");
    co_await settle();
    EXPECT(ui().path_open());
    fake.dropped = {other};
    co_await settle();
    EXPECT(shows("Open Magnetic helix and leave the change you made?"));
    click("Cancel");
    co_await settle();

    // The next save is a save and nothing more.
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type(road);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(fake.title == "MalloySim - Kept road");
    EXPECT(!shows("Not saved"));

    // The file that is open, opened again with Save first: what comes up is what was saved.
    ui().select(thing("box_stack.scn", EntityKind::Body, 1));
    key(ImGuiKey_Delete);
    co_await settle();
    ui().request(road);
    co_await settle();
    EXPECT(shows("Open Kept road and leave the change you made?"));
    click("Save first");
    co_await frames(8);
    EXPECT(ui().selection() == no_id);
    EXPECT(!shows("Not saved"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows("Not saved")); // the change is there to be taken back
    key(ImGuiMod_Ctrl | ImGuiKey_Y);
    co_await settle();

    // A scene that ships with the program is never written over.
    ui().request(std::string{MALLOY_SCENE_DIR} + "/car_braking.mscene");
    co_await frames(8);
    fake.dialog = viewer::FileDialogResult::Canceled;
    const int asked = fake.dialogs;
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(fake.dialogs == asked + 1);
    EXPECT(fake.suggested == "car_braking.mscene");

    // Nor is a copy of one that is as it came.
    std::filesystem::copy_file(std::string{MALLOY_SCENE_DIR} + "/car_braking.mscene",
                               std::filesystem::path{place}.parent_path() / "car_braking.mscene");
    EXPECT(ui().picker().ships(
        (std::filesystem::path{place}.parent_path() / "car_braking.mscene").string()));
    EXPECT(!ui().picker().ships(road));

    // Its checks go with it, each at its moment when the step is another one.
    fake.dialog = viewer::FileDialogResult::Chosen;
    fake.dialog_path = place + "_braking.mscene";
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    const auto first = malloy::scene::open_scene_file(std::string{MALLOY_SCENE_DIR} +
                                                      "/car_braking.mscene");
    auto kept = malloy::scene::open_scene_file(fake.dialog_path);
    EXPECT(kept.run.has_value());
    EXPECT(!first.file.checks.empty() && kept.file.checks == first.file.checks);
    const auto checked_at = [] {
        return malloy::scene::open_scene_file(fake.dialog_path).file.checks.front().tick;
    };
    const std::uint64_t before = checked_at();
    const auto first_body = first.run->worlds().ids(EntityKind::Body).front();
    click("One step");
    co_await settle();
    ui().select(first_body); // what was to come is dropped, and kept as a copy
    key(ImGuiKey_Delete);
    co_await settle();
    click("Menu");
    co_await settle();
    click("Scene settings");
    co_await settle();
    fill_in("##Fixed timestep ", "0.005");
    click("Start again with these");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(checked_at() == 2 * before);
    key(ImGuiKey_Escape);
    co_await settle();
    click("Menu");
    co_await settle();
    click("Kept copies");
    co_await settle();
    click("Go back to it");
    co_await frames(8);
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(checked_at() == before);
}

// A scene that was saved past its end stands there again.
Script past_its_end()
{
    co_await settle();
    co_await frames(30);
    EXPECT(shown_step() == 55);
    EXPECT(!shows("Not saved"));
}

// Where the answers do not fit beside each other they stand under each other, whole.
Script leaving_a_small_window()
{
    fake.width = 480.0F;
    fake.height = 360.0F;
    co_await settle();
    for (int i = 0; i < 4; ++i)
    {
        key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    }
    ui().select(thing("box_stack.scn", EntityKind::Body, 2));
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(shows("Not saved"));
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    for (const char* name : {"Save first", "Quit without saving", "Cancel"})
    {
        const auto at = find(name);
        EXPECT(at.has_value());
        EXPECT(at->Min.x == find("Cancel")->Min.x);
        EXPECT(at->Min.x >= 0.0F && at->Max.x <= fake.width);
    }
}

// A file whose steps come out otherwise here says so.
Script a_parted_run()
{
    co_await settle();
    EXPECT(!shows("no longer what it was when it was saved"));
    key(ImGuiKey_Space);
    co_await frames(200);
    EXPECT(shows("no longer what it was when it was saved"));
    key(ImGuiKey_Space);
    fake.dialog = viewer::FileDialogResult::Chosen;
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(shows("Saved as "));
    EXPECT(!shows("no longer what it was when it was saved")); // the file is this run now
}

// A road: the view goes along with the first car, the pedals come first, and a car is moved
// along the road and no other way.
Script a_road()
{
    using malloy::view3d::Handle;
    using viewer::Tool;
    co_await settle();
    const Id car = ui().selection();
    EXPECT(car != no_id);
    EXPECT(shows("Following"));
    EXPECT(shows("The width of the road and the size of a car are for show")); // the simple look
    EXPECT(fake.text.find("Throttle") < fake.text.find("Mass"));
    key(ImGuiKey_7); // it cannot be turned
    co_await settle();
    EXPECT(ui().tool() == Tool::Select);

    key(ImGuiKey_6);
    co_await settle();
    EXPECT(ui().tool_marks().handles.size() == 1);
    EXPECT(ui().tool_marks().handles[0].part == Handle::X);
    EXPECT(shows("Drag the arrow to move it along the road"));
    key(ImGuiKey_8);
    co_await settle();
    EXPECT(!ui().tool_marks().handles.empty());
    EXPECT(!ui().tool_marks().path.empty());
    EXPECT(shows("Drag the ring: how fast it goes along the road"));
    key(ImGuiKey_5);

    // It drives on with nothing selected, and the view with it.
    key(ImGuiKey_Space);
    co_await frames(20);
    ui().select(no_id);
    co_await frames(20);
    EXPECT(shown_step() > 30);
    EXPECT(!shows("Not saved"));
    ui().select(car);
    co_await settle();
    EXPECT(shows("Following"));
}

// Tanks and a pipe: their numbers, the tools that do something there, and things to add.
Script tanks_and_pipes()
{
    using malloy::view3d::Handle;
    using viewer::Tool;
    const Id first = 2; // as the file has them
    const Id pipe = 4;
    co_await settle();
    EXPECT(shows("Not for designing a real water supply, a dam or a pressure vessel"));
    EXPECT(shows("First") && shows("2 m deep") && shows("0.4 m deep"));
    key(ImGuiKey_Space);
    co_await frames(60);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shows(" L/s")); // beside the pipe

    // A pipe has its width in mm, and no numbers of a pump while it has none.
    ui().select(pipe);
    fake.height = 1300.0F; // all of its numbers
    co_await settle();
    EXPECT(shows("Inside width 50\n"));
    EXPECT(!shows("Most lift") && !shows("Pump speed") && !shows("Width of the jet"));
    EXPECT(shows("Roughness (a guess)"));
    EXPECT(shows("First") && shows("Second")); // what it joins
    EXPECT(shows(" bar") && !shows("Follow"));
    set_number("##diameter 0", "80");
    co_await settle();
    EXPECT(shows("50 mm at the start") && shows("Inside width 80 mm"));
    click("Put a pump in");
    co_await settle();
    EXPECT(shows("Most lift (?) 26.7") && shows("Pump speed (?) 1") && shows("Most flow (?) 6\n"));
    EXPECT(shows("Efficiency (a guess) (?) 0.6"));
    EXPECT(!shows("Put a pump in"));
    set_number("##pump_head 0", "0"); // and out again
    co_await settle();
    EXPECT(shows("Put a pump in") && !shows("Most lift (?)"));

    // It can be moved over the ground and up, and not turned, thrown or made larger.
    for (const ImGuiKey no : {ImGuiKey_7, ImGuiKey_8, ImGuiKey_9})
    {
        key(no);
        co_await settle();
        EXPECT(ui().tool() == Tool::Select);
    }
    key(ImGuiKey_6);
    co_await settle();
    EXPECT(shows("A pipe goes where its ends go"));
    ui().select(first);
    co_await settle();
    EXPECT(ui().tool_marks().handles.size() == 4);
    ImVec2 at = handle(Handle::Z, 1);
    mouse_to(at.x, at.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(at.x, at.y - 40.0F);
    co_await frames(4);
    EXPECT(shows(" m up"));
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(shows("0 m at the start")); // the height of its floor
    at = handle(Handle::Free, 0);
    mouse_to(at.x - 5.0F, at.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(at.x + 50.0F, at.y + 30.0F);
    co_await frames(4);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(shows("Place on the ground 0.") && shows(" m up") == false);

    // What there is to add. A tap goes to the selected tank.
    key(ImGuiKey_5);
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await frames(18);
    EXPECT(shows("Things for water"));
    EXPECT(fake.stills.size() == 9);
    click("Tap");
    co_await settle();
    EXPECT(ui().selection() == pipe + 1);
    EXPECT(shows("First"));
    EXPECT(shows("Width of the jet"));
    // It goes up with its tank, also when the height is typed.
    ui().select(first);
    co_await settle();
    set_number("##elevation 0", "3");
    co_await settle();
    ui().select(pipe + 1);
    co_await settle();
    EXPECT(shows("Height where it ends (?) 3\n"));
    key(ImGuiKey_Delete);
    co_await settle();

    // The Script tab says that it cannot make any of it.
    click("Script");
    co_await frames(40);
    EXPECT(shows("A script cannot make tanks and pipes yet"));
}

// A new world of water: what it can begin with, and a bucket poured into its tank.
Script beginning_with_water()
{
    co_await settle();
    click("Tanks, pipes and pumps");
    co_await settle();
    EXPECT(shows("[ Start with Tanks, pipes and pumps ]"));
    for (const char* const one : {"Two tanks and a pipe", "A pump and a water tower",
                                  "The pipes of a house", "Only the ground", "A tank with a tap"})
    {
        EXPECT(shows(one));
    }
    click("Start with Tanks, pipes and pumps");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - A tank with a tap");
    EXPECT(shows("Tank") && shows("1.2 m deep") && shows(" L/s"));
    fake.height = 1300.0F;
    ui().select(Id{2});
    co_await settle();
    click("Pour a bucket in");
    co_await settle();
    EXPECT(shows("1.225 m deep") || shows("1.23 m deep") || shows("1.22 m deep"));
    EXPECT(shows("Pour into Tank 10 liters"));
    EXPECT(!shows("Error"));
    set_number("##level 0", "0.01");
    co_await settle();
    click("Take a bucket out");
    co_await settle();
    EXPECT(shows("Error: Tank does not hold that much water") ||
           shows("Error: Does not hold that much water"));
    ui().select(Id{3});
    co_await settle();
    ui().select(Id{2});
    co_await settle();
    EXPECT(!shows("Error"));
    click("Take a bucket out");
    co_await settle();
    EXPECT(shows("Error"));
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(shows("1.2 m deep") && !shows("Error"));
    ui().select(Id{3}); // the tap is no tank
    co_await settle();
    EXPECT(!shows("Pour a bucket in"));
}

// The lab beside water: the depth of a barrel with a hole, what theory says it is, and a line for
// each tank and each pipe.
Script lab_of_water()
{
    co_await settle();
    key(ImGuiKey_Space);
    co_await frames(120);
    key(ImGuiKey_Space);
    click("Lab");
    co_await settle();
    EXPECT(shows("Barrel: Water depth") && shows("Known: 0.89"));
    EXPECT(shows("Water balance") && shows("Energy balance"));
    const ImRect under = *find("graph"); // the choice of the quantity is right above it
    click_at(under.Min.x + 150.0F, under.Min.y - 36.0F);
    co_await settle();
    EXPECT(shows("Hole: Flow") && shows("Water in tanks") && shows("Lost by the step"));
    click("Hole: Flow");
    co_await settle();
    EXPECT(shows("{ Hole: Flow }") && shows(" m^3/s at step"));
}

// Water that is pushed in where it cannot get out again stops the run, and it says where.
Script water_that_is_stuck()
{
    co_await settle();
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shows("Step 1 failed. Meter gets more water than can leave it. This is step 0"));
}

// A main gives a pressure, and the full look has glass, water and pipes.
Script a_house_with_water()
{
    fake.full_look = true;
    co_await settle();
    EXPECT(shows("Main") && shows("4.01 bar"));
    EXPECT(fake.world.has_value());
    const auto count = [](viewer::Bar::Stuff stuff) {
        return std::count_if(fake.world->bars.begin(), fake.world->bars.end(),
                             [stuff](const viewer::Bar& b) { return b.stuff == stuff; });
    };
    EXPECT(count(viewer::Bar::Stuff::Solid) > 12);
    EXPECT(count(viewer::Bar::Stuff::Cone) == 0); // nothing has moved yet
    key(ImGuiKey_Space);
    co_await frames(100);
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(count(viewer::Bar::Stuff::Cone) > 3);
    EXPECT(shows("To the kitchen") && shows("0 L/s"));
    // The shower is hidden with its jet.
    const auto before = fake.world->bars.size();
    ui().select(Id{10});
    co_await settle();
    EXPECT(shows("Shower"));
    key(ImGuiKey_H);
    co_await settle();
    EXPECT(fake.world->bars.size() < before - 9);
}

// The scenes are listed with the scenarios, by what they are about.
Script scene_files()
{
    co_await settle();
    click("All scenes");
    co_await settle();
    EXPECT(ui().scenes_open());
    type("eight real");
    co_await settle();
    EXPECT(ui().picker().chosen() != nullptr);
    EXPECT(ui().picker().chosen()->file_name == "car_eight_real_cars.mscene");
    EXPECT(ui().picker().refusal().empty());
    EXPECT(shows("8 cars"));
    click("Open this scene");
    co_await frames(8);
    EXPECT(fake.title == "MalloySim - Car eight real cars");

    // One kind at a time, each row with its picture.
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    key(ImGuiKey_Delete);
    click("Road");
    co_await frames(12);
    EXPECT(ui().picker().search().empty());
    EXPECT(ui().picker().rows().size() == 7); // and the heading
    EXPECT(fake.stills.size() >= 6);
    click("2D");
    co_await settle();
    EXPECT(ui().picker().refusal() == "2D: run with malloy_nbody_terminal");
    click("Springs");
    co_await settle();
    EXPECT(ui().picker().chosen()->file_name == "spring_tetrahedron.scn");
    type("x");
    click("All");
    co_await settle();
    EXPECT(ui().picker().chosen() != nullptr);
}

// A script runs beside the window: time for it, while the window goes on.
bool script_back()
{
    std::this_thread::sleep_for(std::chrono::milliseconds{2});
    return ui().desk().current();
}

// Where a wire begins or ends: at the edge of a box, beside the field of an input, or in the
// first line under the title for what the node gives.
ImVec2 input_end(int node, int input)
{
    const std::string name = "node " + std::to_string(node) + " input " + std::to_string(input);
    std::optional<ImRect> rect = find("##" + name);
    rect = rect ? rect : find("##wire to " + name);
    // The map can be drawn smaller, and a field is 190 wide at its full size.
    return rect ? ImVec2(rect->Min.x - 11.0F * rect->GetWidth() / 190.0F, rect->GetCenter().y)
                : ImVec2(0.0F, 0.0F);
}
ImVec2 output_end(int node)
{
    const std::optional<ImRect> menu = find("##menu of node " + std::to_string(node));
    const float zoom = menu ? menu->GetWidth() / 24.0F : 1.0F;
    return menu ? ImVec2(menu->Max.x + 4.0F * zoom, menu->Min.y + 47.5F * zoom)
                : ImVec2(0.0F, 0.0F);
}
void pull(const ImVec2& from, const ImVec2& to)
{
    mouse_to(from.x, from.y);
    mouse_to(from.x, from.y);
    mouse(ImGuiMouseButton_Left, true);
    for (int i = 1; i <= 4; ++i)
    {
        mouse_to(from.x + (to.x - from.x) * static_cast<float>(i) / 4.0F,
                 from.y + (to.y - from.y) * static_cast<float>(i) / 4.0F);
    }
    mouse_to(to.x, to.y);
    mouse(ImGuiMouseButton_Left, false);
}

// The Nodes tab: a graph is begun, built, changed and built again, and everything in it goes
// through the one Undo without touching the run.
Script nodes_tab()
{
    co_await settle();
    click("Nodes");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Nodes);
    EXPECT(shows("Nodes build things for you"));
    EXPECT(!shows("Not saved"));
    const std::size_t before = fake.corners;
    click("Begin with an example");
    co_await settle();
    const viewer::NodeDesk& desk = ui().node_desk();
    EXPECT(desk.graph().nodes.size() == 3 && desk.graph().links.size() == 2);
    EXPECT(shows("Gives 12 things, not built yet"));
    EXPECT(shows("Not saved"));
    EXPECT(fake.corners == before); // nothing in the scene is another

    EXPECT(!desk.built_before());
    key(ImGuiMod_Ctrl | ImGuiKey_Enter); // the button is called as the Build tab is
    co_await settle();
    EXPECT(desk.built_before());
    EXPECT(shows("Built: 12 new"));
    EXPECT(find("Build it again").has_value());
    EXPECT(fake.corners > before);

    // Another number, and what it will do is said before it does it.
    set_number("##node 2 input 2", "8");
    co_await settle();
    EXPECT(shows("How many 12 to 8, not used yet"));
    click("Undo");
    co_await settle();
    EXPECT(!shows("not used yet") && desk.graph().nodes.at(2).values.at(2) == 12.0);
    click("Redo");
    co_await settle();
    EXPECT(shows("How many 12 to 8, not used yet"));
    click("Build it again");
    co_await settle();
    EXPECT(shows("7 changed, 4 taken out"));
    set_number("##node 2 input 2", "0");
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).values.at(2) == 8.0); // it cannot be that
    EXPECT(!desk.refusal().empty());
    set_number("##node 1 input 3", "1.5");
    co_await settle();
    EXPECT(desk.refusal().empty() && shows("Height 1 to 1.5, not used yet"));

    // A drag is one step for Undo, and the run goes on meanwhile.
    click("Play");
    co_await settle();
    EXPECT(playing());
    const std::optional<ImRect> field = find("##node 2 input 3");
    EXPECT(field.has_value());
    pull(field->GetCenter(), ImVec2(field->GetCenter().x + 40.0F, field->GetCenter().y));
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).values.at(3) > 2.6);
    EXPECT(playing());
    const std::uint64_t then = shown_step();
    click("Undo");
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).values.at(3) == 2.5);
    EXPECT(playing() && shown_step() >= then);
    key(ImGuiKey_Space);
    co_await settle();
}

// The map itself: boxes are moved, wires are pulled, and nodes come and go, by the mouse and
// by the keyboard.
Script map_of_nodes()
{
    fake.width = 1600.0F; // with room for all of it at its full size
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();

    // A box by its title. Where it stands is no change of what is built.
    const ImRect menu = find("##menu of node 2").value();
    const double x = desk.graph().nodes.at(2).x;
    pull(ImVec2(menu.Min.x - 60.0F, menu.GetCenter().y),
         ImVec2(menu.Min.x - 60.0F + 20.0F, menu.GetCenter().y + 90.0F));
    co_await settle();
    // Its wires end on a grid, so that boxes are easily put in line.
    EXPECT(std::abs(desk.graph().nodes.at(2).x - x - 20.0) <= 16.0);
    EXPECT(std::abs(desk.graph().nodes.at(2).y - 90.0) <= 16.0);
    EXPECT(desk.waiting().empty());
    click("Undo");
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).x == x);
    EXPECT(find("##menu of node 2")->Min.x == menu.Min.x); // and there it stands

    // A node by its name, and a wire from it.
    click("Node");
    co_await settle();
    type("seed");
    co_await settle();
    EXPECT(shows("Random number"));
    EXPECT(!shows("Springs between neighbors")); // not in this science
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 4);
    EXPECT(desk.graph().nodes.at(4).kind == malloy::nodes::Kind::Random);
    co_await frames(3);
    pull(output_end(4), input_end(2, 3));
    co_await settle();
    EXPECT(desk.graph().links.size() == 3);
    EXPECT(find("##wire to node 2 input 3").has_value()); // in place of its number
    EXPECT(desk.shown(4, 4) != nullptr);

    // What does not fit is refused, and says why while the wire is over it.
    const ImVec2 from = output_end(1);
    const ImVec2 to = input_end(2, 2);
    mouse_to(from.x, from.y);
    mouse_to(from.x, from.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to((from.x + to.x) * 0.5F, (from.y + to.y) * 0.5F);
    mouse_to(to.x, to.y);
    mouse_to(to.x, to.y);
    co_await settle();
    EXPECT(shows("How many takes a number, and these are things."));
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(desk.graph().links.size() == 3);

    // Delete takes out the box, and no thing of the scene.
    ui().select(thing("box_stack.scn", EntityKind::Body, 0));
    co_await settle();
    const ImRect random = find("##menu of node 4").value();
    click_at(random.Min.x - 40.0F, random.GetCenter().y);
    co_await settle();
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 3 && desk.graph().links.size() == 2);
    EXPECT(ui().selection() == thing("box_stack.scn", EntityKind::Body, 0));
    click("Undo");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 4 && desk.graph().links.size() == 3);
    EXPECT(std::abs(find("##menu of node 4")->Min.x - random.Min.x) < 1.0F);

    // A wire can be laid without pulling it, and taken out in the same way.
    click("##menu of node 2");
    co_await settle();
    click("How many");
    co_await settle();
    EXPECT(shows("How many of Ring"));
    click("Random number");
    co_await settle();
    EXPECT(desk.graph().links.size() == 4);
    click("##wire to node 2 input 2");
    co_await settle();
    EXPECT(shows("comes in"));
    click("Random number");
    co_await settle();
    EXPECT(desk.graph().links.size() == 3);

    // Its name, another one like it, and out.
    click("##menu of node 1");
    co_await settle();
    fill_in("##node name", "Pillar");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.at(1).name == "Pillar");
    click("##menu of node 1");
    co_await settle();
    click("Another one like it");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 5);
    co_await frames(20); // the map goes to it
    click("##menu of node 5");
    co_await settle();
    click("Take it out");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 4);

    // What is folded away, and what a menu says.
    EXPECT(!find("##node 1 input 5"));
    click("##more of node 1");
    co_await settle();
    EXPECT(find("##node 1 input 5").has_value());
    click("##choice of node 2");
    co_await settle();
    click("Not turned");
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).word == "keep");

    click("Tidy");
    co_await settle();
    EXPECT(desk.graph().nodes.at(1).x == 0.0);
    EXPECT(desk.graph().nodes.at(2).x > 212.0);
    click("Show all");
    co_await settle();
    co_await frames(5);
    EXPECT(find("##menu of node 3")->Max.x < ui().layout().lab.x + ui().layout().lab.w);

    // F does the same, also with the keyboard on the edge that made the panel lower.
    const auto apart = [] {
        return find("##menu of node 3")->Min.x - find("##menu of node 2")->Min.x;
    };
    const float wide = apart();
    const ImRect edge = find("The edge over the nodes").value();
    pull(edge.GetCenter(), ImVec2(edge.GetCenter().x, 800.0F));
    co_await settle();
    EXPECT(std::abs(apart() - wide) < 1.0F); // the map stays as it is
    key(ImGuiKey_F);
    co_await settle();
    co_await frames(5);
    EXPECT(apart() < 0.9F * wide);
}

// Without a mouse: to a field of a box that is out of sight, which the map then shows.
Script nodes_by_keyboard()
{
    fake.width = 900.0F;
    fake.height = 560.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    for (int i = 0; i < 12 && focused() != "Stones in a ring"; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
    }
    EXPECT(focused() == "Stones in a ring");
    for (int i = 0; i < 40 && focused() != "##node 2 input 3"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "##node 2 input 3");
    co_await frames(20);
    const ImRect field = find("##node 2 input 3").value();
    EXPECT(field.Min.y > ui().layout().lab.y && field.Max.y < ui().layout().bar.y);
    EXPECT(shows("Radius, at least 0. Drag to change it") || shows("Radius, from 0"));
    key(ImGuiKey_Enter);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("4");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).values.at(3) == 4.0);
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.built_before());
    key(ImGuiMod_Ctrl | ImGuiKey_Z); // the build, and then the edit
    co_await settle();
    EXPECT(!desk.built_before() && desk.graph().nodes.at(2).values.at(3) == 4.0);
    key(ImGuiMod_Ctrl | ImGuiKey_Z);
    co_await settle();
    EXPECT(desk.graph().nodes.at(2).values.at(3) == 2.5);

    // A wire laid from the list: its input has the keyboard still, and so it has without it.
    click("Node");
    co_await settle();
    type("seed");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    for (const auto& [by, name] :
         {std::pair{ImGuiKey_Tab, "##menu of node 2"}, std::pair{ImGuiKey_DownArrow, "Radius"},
          std::pair{ImGuiKey_DownArrow, "Random number"}})
    {
        for (int i = 0; i < 40 && focused() != name; ++i)
        {
            key(by);
            co_await settle();
        }
        EXPECT(focused() == name);
        key(ImGuiKey_Enter);
        co_await settle();
    }
    EXPECT(desk.graph().links.size() == 3);
    EXPECT(focused() == "##wire to node 2 input 3");

    // And a box that is taken out hands the keyboard on, so that Tab goes on from there.
    for (int i = 0; i < 40 && focused() != "##node 1 input 2"; ++i)
    {
        key(ImGuiMod_Shift | ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "##node 1 input 2");
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(!desk.graph().nodes.contains(1));
    EXPECT(focused() == "Stones in a ring");
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Node");
}

// What is wrong is said whole, in a small window as well, and its box is marked.
Script wrong_units()
{
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    co_await frames(10);
    fill_in("##unit of node 2", "m");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().node_desk().graph().nodes.at(2).word == "m");
    EXPECT(shows("Distance for a time: Time once round needs s, and gets m."));
    EXPECT(ui().node_desk().wrong_at() == 3);
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await settle();
    EXPECT(!shows("Built")); // it cannot be
    fake.width = 480.0F;
    fake.height = 800.0F;
    co_await settle();
    EXPECT(shows("Error:"));
    EXPECT(shows("Time once round"));
    fill_in("##unit of node 2", "meters");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().node_desk().graph().nodes.at(2).word == "m"); // that is no unit
    EXPECT(!ui().node_desk().refusal().empty());
    fill_in("##unit of node 2", "s");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().node_desk().wrong().empty() && !shows("Error:"));
}

// The edge between the world and the nodes, and the graphs of a scene.
Script nodes_and_the_world()
{
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    const float first = ui().view().h;
    const ImRect edge = find("The edge over the nodes").value();
    pull(edge.GetCenter(), ImVec2(edge.GetCenter().x, edge.GetCenter().y + 100.0F));
    co_await settle();
    EXPECT(std::abs(ui().view().h - first - 100.0F) < 2.0F);
    key(ImGuiKey_UpArrow);
    co_await settle();
    EXPECT(ui().view().h < first + 99.0F);
    pull(find("The edge over the nodes")->GetCenter(), ImVec2(600.0F, 5.0F));
    co_await settle();
    EXPECT(ui().view().h >= 150.0F); // some of the world stays

    click("Begin with nothing");
    co_await settle();
    const Id one = ui().node_desk().recipe();
    EXPECT(shows("Gives 0 things, not built yet"));
    click("Nodes");
    co_await settle();
    EXPECT(ui().node_desk().recipe() == one);
    key(ImGuiKey_Escape);
    co_await settle();
    ui().select(no_id);
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Nodes);
}

// Wires by the hand: to an empty place, from one input to another, and off. And the keys of
// the map, wherever the pointer is.
Script pulling_wires()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    const auto wired = [&](int from, int to, int in) {
        return std::any_of(desk.graph().links.begin(), desk.graph().links.end(),
                           [&](const auto& l) { return l.from == from && l.to == to && l.in == in; });
    };

    // A radius that comes from a number of its own: it begins with the unit and the value that
    // were there, so nothing is another yet.
    const ImVec2 empty(input_end(1, 1).x + 60.0F, ui().layout().bar.y - 60.0F);
    pull(input_end(2, 3), empty);
    co_await settle();
    EXPECT(shows("Random number") && !shows("Scatter")); // what gives a number, and no more
    type("number");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    co_await frames(20);
    EXPECT(desk.graph().nodes.size() == 4 && wired(4, 2, 3));
    EXPECT(desk.graph().nodes.at(4).word == "m" && desk.graph().nodes.at(4).values.at(1) == 2.5);
    EXPECT(desk.wrong().empty());

    // From one input to another, and the wire goes along.
    click("Show all");
    co_await settle();
    co_await frames(10);
    pull(input_end(2, 3), input_end(1, 1));
    co_await settle();
    EXPECT(wired(4, 1, 1) && !wired(4, 2, 3));
    // Off it, and it is gone.
    const ImVec2 from = input_end(1, 1);
    mouse_to(from.x, from.y);
    mouse_to(from.x, from.y);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(from.x - 40.0F, from.y + 30.0F);
    mouse_to(from.x - 80.0F, from.y + 60.0F);
    mouse_to(from.x - 80.0F, from.y + 60.0F);
    co_await settle();
    EXPECT(shows("Let go here to take this wire out"));
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(desk.graph().links.size() == 2 && desk.graph().nodes.size() == 4);

    // A number in meters goes to the radius of a new ring, and not to how many.
    const ImRect number = find("##menu of node 4").value();
    pull(output_end(4), ImVec2(number.Max.x + 200.0F, number.GetCenter().y + 60.0F));
    co_await settle();
    type("circle");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    co_await frames(20);
    EXPECT(desk.graph().nodes.at(5).kind == malloy::nodes::Kind::Ring && wired(4, 5, 3));

    // The keys are about what is chosen, also with the pointer over the world.
    const ImRect ring = find("##menu of node 5").value();
    click_at(ring.Min.x - 40.0F, ring.GetCenter().y);
    co_await settle();
    mouse_to(800.0F, 200.0F);
    key(ImGuiMod_Ctrl | ImGuiKey_D);
    co_await settle();
    co_await frames(20);
    EXPECT(desk.graph().nodes.size() == 6);
    EXPECT(desk.graph().nodes.at(6).kind == malloy::nodes::Kind::Ring);
    key(ImGuiKey_Delete); // the copy is the one that is chosen now
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 5 && !desk.graph().nodes.contains(6));

    // A right click offers the nodes, and the new one stands where it was.
    click("Show all");
    co_await settle();
    co_await frames(10);
    const ImVec2 here(ui().layout().lab.x + 40.0F, ui().layout().lab.y + 90.0F);
    mouse_to(here.x, here.y);
    mouse(ImGuiMouseButton_Right, true);
    mouse(ImGuiMouseButton_Right, false);
    co_await settle();
    type("seed");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 6);
    EXPECT(std::abs(find("##menu of node 7").value().Min.y - here.y) < 40.0F);
}

// Chooses all boxes that a rectangle around these two touches.
void choose_boxes(int first, int last)
{
    const std::optional<ImRect> from = find("##menu of node " + std::to_string(first));
    const std::optional<ImRect> to = find("##menu of node " + std::to_string(last));
    if (!from || !to)
    {
        report() << "there is no such box\n";
        fake.failed = true;
        return;
    }
    pull(ImVec2(from->Max.x - 232.0F, from->Max.y + 300.0F),
         ImVec2(to->Max.x + 16.0F, to->Min.y - 10.0F));
}

// The field of the card with this name, counted from the first one down.
std::string on_card(const std::string& name, std::size_t which)
{
    for (const Item& item : fake.items)
    {
        if (item.label.starts_with("##about ") && item.label.ends_with(" " + name) && which-- == 0)
        {
            return item.label;
        }
    }
    return "the field " + name + " of the card";
}

// On the title of a box, twice.
void open_box(int node)
{
    const ImRect menu = find("##menu of node " + std::to_string(node)).value_or(ImRect{});
    click_at(menu.Min.x - 60.0F, menu.GetCenter().y);
    mouse(ImGuiMouseButton_Left, true);
    mouse(ImGuiMouseButton_Left, false);
}

// A node made of boxes: what it is called, what can change in it, what is inside, one that is
// different from the others, and the way back to the boxes.
Script own_node()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    EXPECT(!find("Make my node"));
    choose_boxes(1, 2);
    co_await settle();
    co_await frames(3);
    click("Make my node");
    co_await settle();
    co_await frames(3);
    EXPECT(desk.graph().nodes.size() == 2 && desk.document().definitions.size() == 1);
    EXPECT(shows("A node made of nodes") && shows("Gives 12 things, not built yet"));
    const std::string id = desk.document().definitions.begin()->first;
    const auto mine = [&]() -> const malloy::nodes::Definition& {
        return desk.document().definitions.at(id);
    };
    const int node = desk.graph().nodes.rbegin()->first;
    EXPECT(desk.graph().nodes.at(node).word == id);

    fill_in("##about name", "Domino ring");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(mine().name == "Domino ring" && desk.graph().nodes.at(node).name == "Domino ring");
    fill_in("##about line", "Stones in a circle");
    key(ImGuiKey_Escape); // and it is not used
    co_await settle();
    EXPECT(mine().about.empty() && shows("A node made of nodes"));
    fill_in("##about name", "");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(mine().name == "Domino ring" && shows("The node needs a name."));

    // What can change from outside.
    EXPECT(mine().ports.size() == 1);
    click("Let more of it change");
    co_await settle();
    EXPECT(shows("Stone: Height") && shows("Ring: How many"));
    click("Stone: Height");
    co_await settle();
    click("Ring: How many");
    co_await settle();
    EXPECT(mine().ports.size() == 3 && !find("Stone: Height"));
    EXPECT(mine().ports[1].label == "Height" && mine().ports[1].start == 1.0);
    EXPECT(shows("Gives 12 things")); // it is as it was
    fill_in(on_card("highest", 1), "20");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(mine().ports[2].highest == 20.0);
    fill_in(on_card("start", 1), "30");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(mine().ports[2].start == 12.0 && !desk.graph().nodes.empty());
    fill_in(on_card("lowest", 1), "few");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("This is not a number: few"));
    click("Done");
    co_await settle();
    EXPECT(!shows("A node made of nodes"));

    // It is changed from outside as any other node is.
    const int many = mine().ports[2].number;
    set_number("##node " + std::to_string(node) + " input " + std::to_string(many), "6");
    co_await settle();
    EXPECT(shows("Gives 6 things"));

    // Inside. Esc goes out again, and so does the arrow.
    open_box(node);
    co_await settle();
    co_await frames(10);
    EXPECT(desk.where() == id && desk.graph().nodes.size() == 2);
    EXPECT(find("##end 1") || shows("Another one"));
    EXPECT(find("Domino ring").has_value());
    set_number("##node 1 input 2", "0.4");
    co_await settle();
    EXPECT(mine().graph.nodes.begin()->second.values.at(2) == 0.4);
    // A box is moved in here, and none of those outside.
    const auto outside = desk.document().graph.nodes;
    const double was = desk.graph().nodes.at(1).y;
    const ImRect inner = find("##menu of node 1").value();
    pull(ImVec2(inner.Min.x - 60.0F, inner.GetCenter().y),
         ImVec2(inner.Min.x - 60.0F, inner.GetCenter().y + 64.0F));
    co_await settle();
    EXPECT(desk.graph().nodes.at(1).y > was + 30.0 && desk.refusal().empty());
    for (const auto& [number, each] : outside)
    {
        EXPECT(desk.document().graph.nodes.at(number).y == each.y);
    }
    // A wire to the last dot of Out is one more thing that it gives.
    const std::optional<ImRect> more = find("##more of Out");
    EXPECT(more.has_value());
    const float zoom = find("##menu of node 1")->GetWidth() / 24.0F;
    pull(output_end(1), ImVec2(more->Min.x - 10.0F * zoom, more->GetCenter().y));
    co_await settle();
    EXPECT(mine().ports.size() == 4 && mine().ports[3].out && mine().ports[3].things);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(desk.where().empty());
    open_box(node);
    co_await settle();
    co_await frames(10);
    EXPECT(desk.where() == id);
    click("Back");
    co_await settle();
    co_await frames(10);
    EXPECT(desk.where().empty() && ui().tab() == viewer::Tab::Nodes);

    // A second one is the same node, until it is made one of its own.
    const ImRect menu = find("##menu of node " + std::to_string(node)).value();
    click_at(menu.Min.x - 60.0F, menu.GetCenter().y);
    key(ImGuiMod_Ctrl | ImGuiKey_D);
    co_await settle();
    co_await frames(20);
    EXPECT(malloy::nodes::uses_of(desk.document(), id) == 2);
    const int other = desk.graph().nodes.rbegin()->first;
    click("##menu of node " + std::to_string(other));
    co_await settle();
    click("Its name and what can change");
    co_await settle();
    EXPECT(shows("It is used twice here"));
    click("Done");
    co_await settle();
    click("##menu of node " + std::to_string(other));
    co_await settle();
    click("Make this one different");
    co_await settle();
    EXPECT(desk.document().definitions.size() == 2 && desk.graph().nodes.at(other).word != id);
    click("Done");
    co_await settle();
    click("##menu of node " + std::to_string(other));
    co_await settle();
    click("Put what is inside in its place");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 4);
    EXPECT(desk.wrong().empty());
}

// The first box that is a node of one's own.
struct MadeNode
{
    std::string id;
    int node{0};
};
MadeNode made_node()
{
    const viewer::NodeDesk& desk = ui().node_desk();
    for (const auto& [number, node] : desk.graph().nodes)
    {
        if (node.kind == malloy::nodes::Kind::Mine)
        {
            return {node.word, number};
        }
    }
    return {};
}

MadeNode made_node_outside()
{
    for (const auto& [number, node] : ui().node_desk().document().graph.nodes)
    {
        if (node.kind == malloy::nodes::Kind::Mine)
        {
            return {node.word, number};
        }
    }
    return {};
}

// A node that is kept for every scene, and two versions of one.
Script my_nodes()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    choose_boxes(1, 2);
    co_await settle();
    co_await frames(3);
    click("Make my node");
    co_await settle();
    co_await frames(3);
    fill_in("##about name", "Domino ring");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Keep in My nodes");
    co_await settle();
    EXPECT(shows("Domino ring is in My nodes, for every scene"));
    EXPECT(!find("Keep in My nodes"));
    click("Take out of My nodes");
    co_await settle();
    click("Keep in My nodes");
    co_await settle();
    EXPECT(find("Take out of My nodes").has_value());

    // Another name here is a version of its own, and the one that is kept can come back.
    fill_in("##about name", "Stone circle");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("The one in My nodes is another version."));
    click("Use that one here");
    co_await settle();
    EXPECT(ui().node_desk().document().definitions.at(made_node().id).name == "Domino ring");
    EXPECT(find("Take out of My nodes").has_value());
    fill_in("##about name", "Circle of dominoes");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Put this one there");
    co_await settle();
    EXPECT(find("Take out of My nodes").has_value());
}

// Another time, in another scene: the list has it.
Script my_nodes_later()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    EXPECT(desk.document().definitions.empty());
    click("Node");
    co_await settle();
    EXPECT(shows("My nodes") && !shows("Made in this scene"));
    type("dominoes");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    co_await frames(3);
    EXPECT(desk.graph().nodes.size() == 4 && desk.document().definitions.size() == 1);
    EXPECT(shows("Circle of dominoes"));
    click("Node");
    co_await settle();
    EXPECT(shows("Made in this scene"));
}

// A node that has another one inside is kept with it, and the one inside is never put in the
// place of another version without a question: not in My nodes, and not in a scene.
Script nested_nodes()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    click("##menu of node 1");
    co_await settle();
    click("Make a node of it");
    co_await settle();
    co_await frames(3);
    fill_in("##about name", "Pillar");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Done");
    co_await settle();
    co_await frames(5);
    const MadeNode pillar = made_node();
    choose_boxes(pillar.node, 2);
    co_await settle();
    co_await frames(3);
    click("Make my node");
    co_await settle();
    co_await frames(3);
    fill_in("##about name", "Fence");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Keep in My nodes");
    co_await settle();
    EXPECT(find("Take out of My nodes").has_value());
    click("Done");
    co_await settle();

    // Another name for the one inside, and then the outer one cannot take it along.
    const int fence = made_node().node;
    open_box(fence);
    co_await settle();
    co_await frames(10);
    EXPECT(ui().node_desk().where() == made_node_outside().id);
    click("##menu of node " + std::to_string(made_node().node));
    co_await settle();
    click("Its name and what can change");
    co_await settle();
    fill_in("##about name", "Post");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Done");
    co_await settle();
    click("Fence"); // its card, from inside
    co_await settle();
    EXPECT(shows("The one in My nodes is another version."));
    click("Put this one there");
    co_await settle();
    EXPECT(shows("Post, which it uses inside, is another version in My nodes."));
    click("Done");
    co_await settle();
}
Script nested_nodes_later()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    const auto add = [](const std::string& name) {
        click("Node");
        frames(3);
        type(name);
        frames(3);
        key(ImGuiKey_Enter);
    };
    add("pillar"); // and not "Post", which nobody kept
    co_await settle();
    co_await frames(20);
    EXPECT(desk.graph().nodes.size() == 4);
    click("##menu of node " + std::to_string(made_node().node));
    co_await settle();
    click("Its name and what can change");
    co_await settle();
    fill_in("##about name", "Column");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Done");
    co_await settle();
    // For a wire that is pulled to an empty place, and it is laid when the question is answered.
    click("Show all");
    co_await settle();
    co_await frames(10);
    const ImVec2 empty(input_end(3, 1).x - 20.0F, ui().layout().bar.y - 90.0F);
    pull(input_end(3, 1), empty); // the wire that was there comes off
    co_await settle();
    pull(input_end(3, 1), empty);
    co_await settle();
    type("fence");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 4);
    EXPECT(shows("Another Pillar is here already"));
    EXPECT(shows("They began as the same node and differ in this:"));
    click("Keep both");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 5 && desk.document().definitions.size() == 3);
    const int fence = desk.graph().nodes.rbegin()->first;
    EXPECT(std::any_of(desk.graph().links.begin(), desk.graph().links.end(),
                       [&](const auto& link) { return link.from == fence && link.to == 3; }));
}

// A node goes only where nodes can be.
Script node_file_elsewhere(std::string file)
{
    co_await settle();
    fake.dropped = {file};
    co_await frames(6);
    EXPECT(shows("There are no nodes for this kind of scene yet."));
    EXPECT(!shows("Not saved") && ui().node_desk().recipe() == no_id);
}

// A node in a file: it is saved, comes into a scene that has none, and meets one that began as
// the same.
Script node_file()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    const std::string place = fake.dialog_path; // where main() wants it
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    choose_boxes(1, 2);
    co_await settle();
    co_await frames(3);
    click("Make my node");
    co_await settle();
    co_await frames(3);
    fake.dialog = viewer::FileDialogResult::Chosen;
    click("Save to a file");
    co_await frames(6);
    EXPECT(std::filesystem::exists(place));

    // The same one again only adds a box.
    const viewer::NodeDesk& desk = ui().node_desk();
    const MadeNode made = made_node();
    fake.dropped = {place};
    co_await frames(6);
    EXPECT(desk.graph().nodes.size() == 3 && desk.document().definitions.size() == 1);
    click("Undo");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 2);

    malloy::nodes::Document sum;
    std::string sum_id;
    std::string no_error = malloy::nodes::add_formula_node(
        sum, "Sum", {{1, "y", "Y", true, false, ""}}, {{1, "a + b"}}, sum_id);
    std::ofstream(place + "_formula.mnode", std::ios::binary)
        << malloy::nodes::write_shared(sum.definitions, sum_id, no_error);

    // Another one of the same origin asks first.
    click("##menu of node " + std::to_string(made.node));
    co_await settle();
    click("Its name and what can change");
    co_await settle();
    fill_in("##about name", "Stone circle");
    key(ImGuiKey_Enter);
    co_await settle();
    click("Done");
    co_await settle();
    fake.dropped = {place};
    co_await frames(6);
    EXPECT(shows("They began as the same node and differ in this:"));
    fake.dropped = {place + "_formula.mnode"}; // the question stays as it is
    co_await frames(6);
    EXPECT(shows("name") && desk.graph().nodes.size() == 3);
    click("Cancel");
    co_await settle();
    click("Undo");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 2 && desk.document().definitions.size() == 1);
    fake.dropped = {place};
    co_await frames(6);
    click("Keep both");
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 3 && desk.document().definitions.size() == 2);
    fake.dropped = {place};
    co_await frames(6);
    click("Use the new one");
    co_await settle();
    EXPECT(desk.document().definitions.at(made.id).name == "My node");

    // Two number signs are part of a name, as everything else that somebody types.
    malloy::nodes::Document named;
    std::string named_id;
    std::string wrong = malloy::nodes::add_formula_node(
        named, "##Hidden", {{1, "y", "Y", true, false, ""}}, {{1, "1"}}, named_id);
    std::ofstream(place + "_named.mnode", std::ios::binary)
        << malloy::nodes::write_shared(named.definitions, named_id, wrong);
    fake.dropped = {place + "_named.mnode"};
    co_await frames(6);
    click("Node");
    co_await settle();
    EXPECT(shows("# #Hidden"));
    key(ImGuiKey_Escape);
    co_await settle();

    // What is no node says so, and nothing is another.
    const std::string broken = place + "_broken.mnode";
    std::ofstream(broken) << "this is no node\n";
    const std::size_t now = desk.graph().nodes.size();
    fake.dropped = {broken};
    co_await frames(6);
    EXPECT(shows("The node could not be opened.") && desk.graph().nodes.size() == now);

}

// It makes a graph of its own there.
Script node_file_first(std::string file)
{
    co_await settle();
    fake.dropped = {file};
    co_await frames(6);
    const viewer::NodeDesk& desk = ui().node_desk();
    EXPECT(ui().tab() == viewer::Tab::Nodes);
    EXPECT(desk.name() == "My node" && desk.graph().nodes.size() == 2);
    EXPECT(shows("Gives 12 things, not built yet"));
}

// A node made of a typed formula, in a scene with units.
Script own_formula()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    const std::size_t before = desk.document().definitions.size();
    click("Node");
    co_await settle();
    type("formula");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    co_await frames(3);
    EXPECT(desk.document().definitions.size() == before + 1);
    EXPECT(shows("A node made of a formula") && shows("gives 1"));
    const int node = desk.graph().nodes.rbegin()->first;
    const std::string id = desk.graph().nodes.at(node).word;
    const auto port = [&](const std::string& word) {
        const auto& ports = desk.document().definitions.at(id).ports;
        const auto at = std::find_if(ports.begin(), ports.end(), [&](const auto& each) {
            return each.word == word && !each.gone;
        });
        return at == ports.end() ? malloy::nodes::Port{} : *at;
    };

    fill_in("##about name", "Speed"); // and its box with it
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.at(node).name == "Speed");
    fill_in(on_card("formula", 0), "sqrt(G * M / r");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("A node made of a formula") && !shows("gives 1")); // what was typed stands
    fill_in(on_card("formula", 0), "sqrt(G * M / r)");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("G").number != 0 && port("M").number != 0 && port("r").number != 0);
    EXPECT(port("a").number == 0 && port("b").number == 0); // nobody had touched them

    // From field to field by the keyboard, also where another unit makes it another input.
    fill_in(on_card("unit", 1), "m^3/kg/s^2");
    key(ImGuiKey_Tab);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("6.6743e-11");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("G").unit == "m^3/(kg s^2)" && port("G").start == 6.6743e-11);
    EXPECT(shows("The formula gives") && desk.shown(node, port("result").number) == nullptr);
    fill_in(on_card("unit", 2), "kg");
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("unit", 3), "m");
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("start", 1), "5.972e24");
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("start", 2), "3.844e8");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("The formula gives m/s, and it should give a number without a unit"));
    fill_in(on_card("unit", 0), "m/s");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("gives 1018.")); // the square root, worked out by hand: 1018.3 m/s
    EXPECT(!find("Bring back G")); // nothing hung on it
    fill_in(on_card("unit", 1), "glorp");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("G").unit == "m^3/(kg s^2)" && shows("glorp"));

    // Backwards too: what was typed counts when a field that stands before it gets the hand.
    fill_in(on_card("start", 2), "7e8");
    click(on_card("start", 1));
    co_await settle();
    EXPECT(port("r").start == 7e8);
    key(ImGuiKey_Escape);
    co_await settle();
    fill_in(on_card("start", 2), "3.844e8");
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(port("r").start == 3.844e8 && shows("A node made of a formula"));
    // A mistake is not said any more once it is put right.
    fill_in(on_card("start", 2), "1,5");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("This is not a number: 1,5"));
    fill_in(on_card("start", 2), "3.844e8");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!shows("This is not a number"));

    // What the formula does not have any more goes only when somebody takes it away.
    fill_in(on_card("formula", 0), "sqrt(G * M / (r + h))");
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("formula", 0), "sqrt(G * M / r)");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("h").number == 0 && !find("Take it away"));
    fill_in(on_card("formula", 0), "G * M");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("r").number != 0);
    click("Take it away");
    co_await settle();
    EXPECT(port("r").number == 0);

    // A line goes in the very moment that a field under it is pressed: the field stays with the
    // word that it belongs to.
    fill_in(on_card("formula", 0), "a * b * c");
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("start", 3), "5"); // after G and M and a
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("start", 4), "7");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("b").start == 5.0 && port("c").start == 7.0);
    const std::string under = on_card("start", 3);
    fill_in(on_card("formula", 0), "b * c");
    click(under);
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(port("a").number == 0 && port("b").start == 5.0 && port("c").start == 7.0);
}

// A number with a unit inside a node can be let out, and one that is pulled out of a dot of Out
// has the unit of that dot.
Script units_of_ends()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    int turn = 0;
    for (const auto& [number, node] : desk.graph().nodes)
    {
        turn = node.kind == malloy::nodes::Kind::Number ? number : turn;
    }
    EXPECT(turn != 0 && desk.graph().nodes.at(turn).word == "s");
    click("##menu of node " + std::to_string(turn));
    co_await settle();
    click("Make a node of it");
    co_await settle();
    co_await frames(3);
    EXPECT(shows("A node made of nodes") && desk.gives() == 4);
    click("Let more of it change");
    co_await settle();
    click("One turn of the Earth");
    co_await settle();
    EXPECT(desk.gives() == 4 && desk.wrong().empty());
    const int made = desk.graph().nodes.rbegin()->first;
    const std::string id = desk.graph().nodes.at(made).word;
    const auto& ports = desk.document().definitions.at(id).ports;
    EXPECT(ports.size() == 2 && ports[1].unit == "s" && ports[1].start > 86000.0);
    click("Done");
    co_await settle();
    open_box(made);
    co_await settle();
    co_await frames(10);
    EXPECT(desk.where() == id);
    const std::optional<ImRect> end =
        find("##end " + std::to_string(desk.document().definitions.at(id).ports.front().number));
    EXPECT(end.has_value());
    const ImVec2 dot(end->Min.x - 10.0F, end->GetCenter().y);
    pull(dot, ImVec2(dot.x - 60.0F, dot.y + 120.0F)); // the wire that was there comes off
    co_await settle();
    pull(dot, ImVec2(dot.x - 60.0F, dot.y + 120.0F));
    co_await settle();
    type("number");
    co_await settle();
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 2);
    EXPECT(desk.graph().nodes.rbegin()->second.word == "s");
    // With the boxes gone In and Out stay in sight.
    click("Tidy");
    co_await settle();
    for (int i = 0; i < 2; ++i)
    {
        co_await frames(20);
        const int last = desk.graph().nodes.rbegin()->first;
        click("##menu of node " + std::to_string(last));
        co_await settle();
        click("Take it out");
        co_await settle();
    }
    co_await frames(10);
    EXPECT(desk.graph().nodes.empty());
    const ImRect out = find("##more of Out").value_or(ImRect{});
    EXPECT(out.Min.y > ui().layout().lab.y && out.Max.y < ui().layout().bar.y);
    key(ImGuiKey_Escape); // and when one comes back to it
    co_await settle();
    EXPECT(desk.where().empty());
    open_box(made);
    co_await settle();
    co_await frames(10);
    EXPECT(desk.where() == id);
    EXPECT(find("##more of Out")->Min.x > find("##more of In")->Max.x);
}

// What is typed on the card counts also when something else than a click ends it, and each field
// stays that of its own input while inputs come and go.
Script typing_on_the_card()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    co_await frames(10);
    const viewer::NodeDesk& desk = ui().node_desk();
    click("##menu of node 1");
    co_await settle();
    click("Make a node of it");
    co_await settle();
    co_await frames(3);
    const MadeNode made = made_node();
    const auto label = [&](std::size_t which) {
        return desk.document().definitions.at(made.id).ports.at(which).label;
    };
    fill_in("##about name", "Pillar");
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(desk.document().definitions.at(made.id).name == "Pillar");
    key(ImGuiKey_Escape);
    co_await settle();

    const auto card = [&] {
        click("##menu of node " + std::to_string(made.node));
        frames(3);
        fake.input.emplace_back([] {
            const std::optional<ImRect> row = find("Its name and what can change");
            ImGui::GetIO().AddMousePosEvent(row ? row->GetCenter().x : 0.0F,
                                            row ? row->GetCenter().y : 0.0F);
        });
        mouse(ImGuiMouseButton_Left, true);
        mouse(ImGuiMouseButton_Left, false);
    };
    card();
    co_await settle();
    click("Let more of it change");
    co_await settle();
    click("Stone: Height");
    co_await settle();
    click("Done");
    co_await settle();
    const int height = desk.document().definitions.at(made.id).ports.at(1).number;
    set_number("##node " + std::to_string(made.node) + " input " + std::to_string(height), "1.5");
    co_await settle();
    card();
    co_await settle();
    // The cross of a row takes one press, also right after its unit was typed.
    fill_in(on_card("unit", 0), "kg");
    key(ImGuiKey_Enter);
    co_await settle();
    fill_in(on_card("label", 0), "Mass");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(label(1) == "Height" && label(2) == "Mass");
    click("Bring back Height");
    co_await settle();
    fill_in(on_card("label", 1), "Weight");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(label(1) == "Height" && label(2) == "Weight");
    fill_in(on_card("unit", 1), "s");
    const ImRect cross = all_of("Take it away").back();
    click_at(cross.GetCenter().x, cross.GetCenter().y);
    co_await settle();
    EXPECT(all_of("Take it away").size() == 1);
}

// Two graphs in a scene, each with its own name and its own things, and what the scripts of the
// same scene make between them.
Script graphs_of_a_scene()
{
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await settle();
    const viewer::NodeDesk& desk = ui().node_desk();
    const Id first = desk.recipe();
    const std::size_t stones = fake.corners;
    EXPECT(shows("Built: 12 new"));
    click("Undo");
    co_await settle();
    EXPECT(!shows("Built:") && fake.corners < stones); // and it is not said any more
    click("Redo");
    co_await settle();
    EXPECT(fake.corners == stones);

    click("Stones in a ring");
    co_await settle();
    click("Another graph, the example");
    co_await settle();
    const Id second = desk.recipe();
    EXPECT(second != first && shows("Gives 12 things, not built yet"));
    click("Stones in a ring");
    co_await settle();
    fill_in("##graph name", "Outer ring");
    key(ImGuiKey_Enter);
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(desk.name() == "Outer ring");
    set_number("##node 2 input 3", "4");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await settle();
    EXPECT(fake.corners > stones);
    const std::size_t both = fake.corners;

    click("Outer ring");
    co_await settle();
    click("Stones in a ring");
    co_await settle();
    EXPECT(desk.recipe() == first && desk.graph().nodes.at(2).values.at(3) == 2.5);
    co_await frames(10); // the map brings it into sight

    // What a refused number would have built is not built.
    click("##node 2 input 2");
    co_await settle();
    type("0");
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await settle();
    EXPECT(!desk.refusal().empty() && !shows("Built"));
    click("##node 2 input 2"); // the same again, by the button this time
    co_await settle();
    type("0");
    click("Build it again");
    co_await settle();
    EXPECT(!desk.refusal().empty() && !shows("Built"));
    click("Build it again"); // and now it is asked for knowing that
    co_await settle();
    EXPECT(desk.refusal().empty() && shows("Built"));

    // A script after that, and then the nodes again: Undo has the nodes first, so the script can
    // not take its own things back.
    ui().show(viewer::Tab::Script);
    for (int i = 0; i < 2000 && !script_back(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    click("Add to the scene");
    co_await settle();
    EXPECT(find("Make it again").has_value());
    const std::size_t all = fake.corners;
    EXPECT(all > both);
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    set_number("##node 2 input 2", "9");
    co_await settle();
    ui().show(viewer::Tab::Script);
    co_await settle();
    EXPECT(!find("Make it again"));
    EXPECT(desk.graph().nodes.at(2).values.at(2) == 9.0 && fake.corners == all);

    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Stones in a ring");
    co_await settle();
    click("Take this graph out");
    co_await settle();
    EXPECT(desk.recipe() == second && fake.corners == all); // what it built stays
    click("Undo");
    co_await settle();
    click("Outer ring");
    co_await settle();
    EXPECT(find("Stones in a ring").has_value());
}

// Another scene whose graph has the same number: nothing of the first map is left.
Script nodes_of_another_scene()
{
    fake.width = 1600.0F;
    fake.height = 1000.0F;
    const viewer::NodeDesk& desk = ui().node_desk();
    Id before = no_id;
    for (const bool again : {false, true})
    {
        co_await settle();
        ui().show(viewer::Tab::Nodes);
        co_await settle();
        click("Begin with an example");
        co_await settle();
        co_await frames(10);
        if (again)
        {
            EXPECT(desk.recipe() == before);
            EXPECT(!shows("Built"));
            break;
        }
        before = desk.recipe();
        const ImRect ring = find("##menu of node 2").value();
        click_at(ring.Min.x - 40.0F, ring.GetCenter().y);
        co_await settle();
        key(ImGuiMod_Ctrl | ImGuiKey_Enter);
        co_await settle();
        EXPECT(shows("Built"));
        key(ImGuiMod_Ctrl | ImGuiKey_T);
        co_await settle();
        type("box stack");
        co_await settle();
        click("Open this scene");
        co_await settle();
        click("Open it"); // what was changed is not kept
        co_await frames(8);
    }
    for (int i = 0; i < 12 && focused() != "Stones in a ring"; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
    }
    EXPECT(focused() == "Stones in a ring");
    key(ImGuiKey_Delete);
    co_await settle();
    EXPECT(desk.graph().nodes.size() == 3); // none of them was chosen
}

// The line over the map in panels of every width: nothing in it covers anything else, and what
// has no room is in the menu.
Script narrow_nodes()
{
    co_await settle();
    ui().show(viewer::Tab::Nodes);
    co_await settle();
    click("Begin with an example");
    co_await settle();
    for (const float width : {1280.0F, 700.0F, 560.0F, 480.0F, 420.0F, 340.0F, 260.0F})
    {
        fake.width = width;
        fake.height = 720.0F;
        co_await settle();
        std::vector<ImRect> row;
        for (const char* name : {"Stones in a ring", "Graphs", "Node", "Tidy", "Show all", "Build"})
        {
            for (const ImRect& rect : all_of(name))
            {
                if (rect.Min.y > ui().layout().lab.y && rect.Max.y < ui().layout().lab.y + 50.0F)
                {
                    row.push_back(rect);
                }
            }
        }
        EXPECT(row.size() >= 3);
        for (std::size_t i = 0; i < row.size(); ++i)
        {
            EXPECT(row[i].Min.x >= 0.0F && row[i].Max.x <= width);
            for (std::size_t j = 0; j < i; ++j)
            {
                EXPECT(row[i].Min.x >= row[j].Max.x || row[j].Min.x >= row[i].Max.x);
            }
        }
    }
    click("Graphs");
    co_await settle();
    click("Tidy");
    co_await settle();
    EXPECT(!find("Take this graph out"));
}

// The Script tab: what a script makes comes into the scene as one change, again with other
// numbers at the same step, and out with Undo.
Script script_tab()
{
    co_await settle();
    click("Script");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Script);
    for (int i = 0; i < 2000 && !script_back(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("It makes 12 things, which come into the scene when you add them."));
    EXPECT(shows("Boxes"));
    EXPECT(!shows("Not saved"));

    key(ImGuiKey_Space); // at a later step than 0
    co_await frames(20);
    key(ImGuiKey_Space);
    co_await settle();
    const std::uint64_t when = shown_step();
    EXPECT(when > 0);
    click("Add to the scene");
    co_await settle();
    EXPECT(shows("Added 12 things. Undo takes them out again."));
    EXPECT(shows("It makes 12 things.") && !shows("which come into"));
    EXPECT(shown_step() == when);
    click("Build");
    co_await settle();
    EXPECT(shows("and 11 more step " + std::to_string(when)));
    click("Script");
    co_await settle();
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_step() == when + 1);

    // Another number, and again at the step where the first ones came.
    set_number("##number Boxes", "20");
    co_await settle();
    EXPECT(ui().desk().chosen());
    click("Make it again");
    for (int i = 0; i < 2000 && !shows("Added 20 things"); ++i)
    {
        script_back();
        co_await frames(1);
    }
    EXPECT(shows("Added 20 things"));
    EXPECT(shown_step() == when);
    click("Build");
    co_await settle();
    EXPECT(shows("and 19 more step " + std::to_string(when)));
    EXPECT(!shows("and 11 more"));
    click("Undo");
    co_await settle();
    EXPECT(!shows("What you changed (") && !shows("and 11 more"));
    EXPECT(shown_step() == when);
    click("Script");
    co_await settle();
    EXPECT(!find("Make it again") && find("Add to the scene"));
    click("Numbers of the script");
    co_await settle();
    EXPECT(!ui().desk().chosen());
}

// What is typed is checked when the hands rest, Esc leaves it as it is, and it is asked about
// before it is lost.
Script writing_a_script(std::string folder)
{
    co_await settle();
    ui().show(viewer::Tab::Script);
    co_await settle();
    for (int i = 0; i < 2000 && !script_back(); ++i)
    {
        co_await frames(1);
    }
    click("##script");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Home);
    type("x = = 1 ");
    co_await settle();
    EXPECT(!playing() && !shows("Line 1:")); // not yet, and a space is no Play here
    co_await frames(30);
    for (int i = 0; i < 2000 && !script_back(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("Line 1: "));
    EXPECT(shows("Not saved"));
    EXPECT(find("Show it").has_value());
    key(ImGuiMod_Ctrl | ImGuiKey_Enter); // which is not added
    co_await frames(30);
    EXPECT(!shows("Added "));
    click("##script");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().desk().text.starts_with("x = = 1 --"));
    EXPECT(ui().tab() == viewer::Tab::Script);

    // An example takes its place once that is settled.
    click("Examples");
    co_await settle();
    EXPECT(shows("Not for this scene. Particles in a grid"));
    EXPECT(!shows("Not for this scene. Dominoes"));
    click("Domino ring");
    co_await settle();
    EXPECT(shows("leave the one you wrote?"));
    EXPECT(ui().desk().text.starts_with("x = = 1 --"));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!shows("leave the one you wrote?"));
    click("Examples");
    co_await settle();
    click("Domino ring");
    co_await settle();
    click("Leave it");
    co_await settle();
    for (int i = 0; i < 2000 && !script_back(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("domino_ring.lua"));
    EXPECT(ui().desk().result()->ok());
    EXPECT(shows("Dominoes"));
    EXPECT(!ui().desk().unsaved());

    // A file of a person's own. What came with the program is not written over.
    click("##script");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("box { mass = 1, size = {1, 1, 1}, at = {5, 0, 3} }");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(ui().path_open() && shows("Save the script"));
    fill_in("##path", folder + "/mine");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!ui().path_open());
    EXPECT(ui().desk().path() == folder + "/mine.lua");
    EXPECT(!ui().desk().unsaved());
    EXPECT(viewer::read_script(folder + "/mine.lua").text == ui().desk().text);
    click("##script");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    for (int i = 0; i < 2000 && !shows("Added 1 thing."); ++i)
    {
        script_back();
        co_await frames(1);
    }
    EXPECT(shows("Added 1 thing."));

    // Typed on, and then the window is to close: first the scene, and then the script.
    click("##script");
    co_await settle();
    type("-");
    co_await settle();
    EXPECT(ui().desk().unsaved());
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    EXPECT(ui().asks_to_quit());
    EXPECT(shows("the change you made and the script you wrote?"));
    click("Save first");
    co_await settle();
    fill_in("##path", folder + "/scripted");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().asks_to_quit());
    EXPECT(shows("Quit and leave the script you wrote?"));
    click("Save first");
    co_await frames(10);
}

// Making it again while it plays and after going back, what is refused, and keys that come at
// another time than they are meant for.
Script script_again(std::string folder)
{
    const auto done = [] {
        script_back();
        return ui().desk().current();
    };
    co_await settle();
    ui().show(viewer::Tab::Script);
    for (int i = 0; i < 2000 && !done(); ++i)
    {
        co_await frames(1);
    }
    key(ImGuiKey_Space);
    co_await frames(20);
    click("Add to the scene");
    co_await settle();
    EXPECT(playing()); // it goes on
    EXPECT(shows("Added 12 things"));
    click("Add more");
    co_await settle();
    key(ImGuiKey_Space);
    co_await settle();
    click("Build");
    co_await settle();
    EXPECT(shows("What you changed (2)"));
    click("Script");
    co_await settle();
    const std::uint64_t stood = shown_step();

    // A number that is put back by hand is the script's own again.
    set_number("##number Boxes", "20");
    co_await settle();
    EXPECT(ui().desk().chosen());
    set_number("##number Boxes", "12");
    co_await settle();
    EXPECT(!ui().desk().chosen());

    // One that the world refuses leaves the run as it was, its later steps included.
    std::ofstream{folder + "/far.lua"}
        << "local mass = param('Mass', 1)\nbox {mass = mass, size = {1, 1, 1}, at = {1e300, 0, 0}}\n";
    fake.dropped = {folder + "/far.lua"};
    co_await frames(3);
    for (int i = 0; i < 2000 && !done(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("far.lua"));
    click("Make it again");
    co_await settle();
    EXPECT(shows("Line 2: "));
    EXPECT(!shows("Added "));
    EXPECT(shown_step() == stood);
    EXPECT(find("Make it again").has_value());

    // While what it added is still ahead, there is nothing to take the place of.
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(!find("Make it again") && find("Add to the scene"));

    // An error in the text leaves the boxes where they are.
    click("##script");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Home);
    type("if ");
    co_await frames(30);
    for (int i = 0; i < 2000 && !done(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("Line "));
    EXPECT(find("##number Mass").has_value());
    set_number("##number Mass", "3");
    co_await settle();
    EXPECT(shows("Mass 3"));
    click("Numbers of the script");
    co_await settle();
    EXPECT(shows("Mass 1"));

    // The keys wait while the question is up.
    fake.dropped = {std::string{MALLOY_SCRIPT_DIR} + "/../scripts/domino_ring.lua"};
    co_await frames(3);
    EXPECT(shows("leave the one you wrote?"));
    key(ImGuiKey_F1);
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(!ui().help_open() && !ui().path_open());
    EXPECT(shows("leave the one you wrote?"));
    key(ImGuiMod_Ctrl | ImGuiKey_Enter); // on Cancel, which has the keyboard
    co_await settle();
    EXPECT(!shows("leave the one you wrote?") && !shows("Added "));
    fake.dropped = {std::string{MALLOY_SCRIPT_DIR} + "/../scripts/domino_ring.lua"};
    co_await frames(3);
    click("Leave it");
    co_await settle();
    EXPECT(shows("domino_ring.lua"));

    // What came with the program is not written over, whatever its path looks like.
    click("##script");
    co_await settle();
    type("-");
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    EXPECT(ui().path_open());
    key(ImGuiKey_Escape);
    co_await settle();

    // To be added when it has run, and then it was left: nothing comes into another scene.
    click("##script");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("for i = 1, 4.5e7 do end box {mass = 1, size = {1, 1, 1}, at = {9, 0, 3}}");
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await frames(2);
    EXPECT(ui().desk().running());
    ui().show(viewer::Tab::World);
    co_await frames(2);
    ui().show(viewer::Tab::Script);
    for (int i = 0; i < 20000 && !done(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("It makes 1 thing, which") || shows("It makes 1 thing."));
    EXPECT(!shows("Added "));

    // Nor in place of another change that was made while it ran.
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    for (int i = 0; i < 20000 && !shows("Added 1 thing"); ++i)
    {
        script_back();
        co_await frames(1);
    }
    EXPECT(shows("Added 1 thing"));
    click("##script");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_Home);
    type(" ");
    key(ImGuiMod_Ctrl | ImGuiKey_Enter);
    co_await frames(3);
    EXPECT(ui().desk().running());
    key(ImGuiKey_Escape); // out of the text, for Undo to be of the scene
    click("Undo");
    for (int i = 0; i < 20000 && !done(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(shows("The scene was changed while it ran, so nothing was added."));

    // F6 comes to the text.
    ui().select(no_id);
    for (int i = 0; i < 8 && focused() != "##script"; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
    }
    EXPECT(focused() == "##script");

    // A place that is gone: the question says why it is asked again.
    key(ImGuiMod_Ctrl | ImGuiKey_S);
    co_await settle();
    fill_in("##path", folder + "/nowhere/mine");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("The script could not be saved."));
    ui().show(viewer::Tab::World);
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await settle();
    EXPECT(ui().asks_to_quit() && shows("Error: The script could not be saved."));
    key(ImGuiKey_Escape);
    co_await settle();
}

// A script file that cannot be read says why, also when it is the first thing that the tab has.
Script unreadable_script(std::string folder)
{
    co_await settle();
    std::ofstream{folder + "/binary.lua", std::ios::binary} << std::string(20, '\0');
    fake.dropped = {folder + "/binary.lua"};
    co_await frames(4);
    EXPECT(ui().tab() == viewer::Tab::Script);
    EXPECT(shows("The script could not be opened. This is no text"));
}

// What a script read of a scene is read again from the next one.
Script script_of_another_scene(std::string folder)
{
    co_await settle();
    std::ofstream{folder + "/units.lua"} << "print('units: ' .. scene.units)\n";
    fake.dropped = {folder + "/units.lua"};
    for (int i = 0; i < 2000 && !shows("units: none"); ++i)
    {
        script_back();
        co_await frames(1);
    }
    EXPECT(shows("units: none"));
    ui().request(folder + "/si.mscene");
    for (int i = 0; i < 2000 && !shows("units: SI"); ++i)
    {
        script_back();
        co_await frames(1);
    }
    EXPECT(shows("units: SI"));
    EXPECT(shows("units.lua"));
}

// The window closes at once while a script runs that only the clock would stop.
Script closing_while_it_runs(std::string folder)
{
    co_await settle();
    std::ofstream{folder + "/slow.lua"}
        << "local s = 'x'\nfor i = 1, 15 do s = s .. s end\n"
           "local t\nwhile true do t = s .. 'y' end\n";
    fake.dropped = {folder + "/slow.lua"};
    co_await frames(3);
    EXPECT(ui().desk().running());
    // Another one does not wait for it.
    std::ofstream{folder + "/quick.lua"} << "print('quick')\n";
    fake.dropped = {folder + "/quick.lua"};
    for (int i = 0; i < 500 && !shows("quick\n"); ++i)
    {
        script_back();
        co_await frames(1);
    }
    EXPECT(ui().desk().result() && ui().desk().result()->output.size() == 1);
    fake.dropped = {folder + "/slow.lua"};
    co_await frames(3);
    EXPECT(ui().desk().running());
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await frames(10);
}

// One that never ends is stopped, and the window goes on while it runs.
Script endless_script(std::string folder)
{
    co_await settle();
    std::ofstream{folder + "/endless.lua"} << "print('begun')\nwhile true do end\n";
    fake.dropped = {folder + "/endless.lua"};
    co_await frames(3);
    EXPECT(ui().tab() == viewer::Tab::Script);
    EXPECT(!ui().desk().current() || !ui().desk().result()->ok());
    key(ImGuiKey_Space);
    co_await frames(10);
    EXPECT(playing() && shown_step() > 0);
    for (int i = 0; i < 20000 && !script_back(); ++i)
    {
        co_await frames(1);
    }
    co_await settle();
    EXPECT(ui().desk().current());
    EXPECT(shows("begun"));
    EXPECT(!ui().desk().result()->ok());
    EXPECT(ui().desk().result()->made.empty());
}

// Build: the list and the numbers are always there, the tools are at the left, and what was
// changed is a way back to its step.
Script building()
{
    co_await settle();
    click("Build");
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Build);
    EXPECT(shows("In this scene"));
    EXPECT(shows("The whole scene"));
    EXPECT(shows("Gravity"));
    EXPECT(shows("Worked out"));
    EXPECT(!shows("What you changed ("));
    EXPECT(ui().selection() == no_id);

    // The tools are the same ones, once.
    EXPECT(find("Move").has_value() && find("Move")->Max.x < 70.0F);
    click("Move");
    co_await settle();
    EXPECT(ui().tool() == viewer::Tool::Move);
    EXPECT(shows("Click a thing to move it"));
    click("Select");

    // A row of the list, by its key too.
    ui().select(thing("box_stack.scn", EntityKind::Body, 2));
    co_await settle();
    EXPECT(shows("[ Follow ]"));
    EXPECT(!shows("The whole scene"));
    key(ImGuiKey_Space);
    co_await frames(20);
    key(ImGuiKey_Space);
    co_await settle();
    const std::string changed = std::to_string(shown_step());
    set_number("##mass 0", "2");
    co_await settle();
    EXPECT(shows("What you changed (1)"));
    EXPECT(shows("Mass 2 M step " + changed));

    // Of everything, and back to where it was.
    click("Play");
    co_await frames(20);
    click("Pause");
    co_await settle();
    EXPECT(std::to_string(shown_step()) != changed);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().selection() == no_id);
    EXPECT(ui().tab() == viewer::Tab::Build);
    EXPECT(shows("Box 3: Mass 2 M step " + changed));
    click("change 0");
    co_await settle();
    EXPECT(std::to_string(shown_step()) == changed);
    EXPECT(ui().tab() == viewer::Tab::Build);

    // The line of time takes a press anywhere on it, and not on the words beside it.
    const ImRect line = *find("Timeline");
    EXPECT(line.Min.x > 100.0F && line.GetHeight() > 50.0F);
    click_at(line.Min.x + line.GetWidth() * 0.1F, line.Min.y + 30.0F);
    co_await frames(60);
    EXPECT(shown_step() > 480 && shown_step() < 520); // of 5,000

    // What is added goes in from here, and its numbers come up under the list.
    key(ImGuiMod_Shift | ImGuiKey_A);
    co_await settle();
    EXPECT(ui().tab() == viewer::Tab::Build && ui().shelf_open());
    click("Tower");
    co_await settle();
    EXPECT(shows("In this scene"));
    ui().select(no_id);
    co_await settle();
    EXPECT(shows("and 4 more step"));
    click("Small box");
    co_await settle();
    EXPECT(shows("Small box"));
    key(ImGuiKey_Delete);
    co_await settle();

    // By keyboard: F6 goes through its parts.
    std::set<std::string> parts;
    for (int i = 0; i < 12; ++i)
    {
        key(ImGuiKey_F6);
        co_await settle();
        parts.insert(focused());
    }
    EXPECT(parts.contains("Select"));
    EXPECT(parts.contains("rows"));

    // The button for the list goes there. In a narrow window it opens it.
    click("Things in this scene");
    co_await settle();
    EXPECT(focused() == "rows");
    for (const auto& [w, h] : {std::pair{800.0F, 600.0F}, std::pair{480.0F, 360.0F},
                               std::pair{1280.0F, 300.0F}, std::pair{320.0F, 200.0F},
                               std::pair{1.0F, 1.0F}, std::pair{800.0F, 600.0F}})
    {
        fake.width = w;
        fake.height = h;
        co_await frames(4);
        EXPECT(ui().tab() == viewer::Tab::Build);
    }
    EXPECT(!shows("In this scene"));
    click("Things in this scene");
    co_await settle();
    EXPECT(ui().things_open());
    EXPECT(shows("[ Open its numbers ]"));
}

// With nothing open: a new world, by mouse and by keyboard, and one of the scenes to try.
Script beginning()
{
    co_await settle();
    EXPECT(ui().start_shown());
    EXPECT(!shows("Back to"));
    EXPECT(shows("[ Start with Space ]"));
    EXPECT(focused() == "Space");
    co_await frames(10);
    EXPECT(fake.stills.size() == 10); // five worlds and five scenes
    // A planned one is no choice.
    click("Factory or plant");
    co_await settle();
    EXPECT(shows("[ Start with Space ]"));
    click("All eight planets");
    co_await settle();
    EXPECT(shows("as far out as they are"));
    click("Start with Space");
    co_await frames(6);
    EXPECT(!ui().start_shown());
    EXPECT(fake.title == "MalloySim - The Sun and eight planets");
    EXPECT(shows("10 days a second"));
    EXPECT(!shows("Not saved"));
    EXPECT(shown_step() == 0 && !playing());
    EXPECT(shows("Neptune"));
    key(ImGuiKey_Space);
    co_await frames(122); // two seconds: 20 days of four steps each
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shown_step() >= 80 && shown_step() <= 86);
    EXPECT(shows("20 d") || shows("21 d") || shows("22 d"));

    // Another one from here: the run waits, and Esc goes back to it.
    const std::uint64_t at = shown_step();
    key(ImGuiKey_Space);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_N);
    co_await settle();
    EXPECT(ui().start_shown());
    EXPECT(shows("Back to The Sun"));
    EXPECT(!find("Play"));
    key(ImGuiKey_Space); // on the chosen world, and not for the run
    key(ImGuiKey_Delete);
    co_await frames(5);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().start_shown());
    EXPECT(!playing());
    EXPECT(shown_step() >= at && shown_step() < at + 5);
    EXPECT(!shows("Not saved"));

    // A card does not stay open behind it, where Esc would close it first.
    click("What is shown");
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_N);
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().start_shown());

    // Enter on the chosen world begins it.
    key(ImGuiMod_Ctrl | ImGuiKey_N);
    co_await settle();
    EXPECT(focused() == "Space");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Begin a new scene and leave the current run"));
    click("Cancel");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();

    // A run that has gone on is asked for first.
    click("Menu");
    co_await settle();
    click("New scene");
    co_await settle();
    click("Empty");
    co_await settle();
    EXPECT(shows("[ Start with Empty ]"));
    click("Start with Empty");
    co_await settle();
    EXPECT(shows("Begin a new scene and leave the current run"));
    click("Cancel");
    co_await settle();
    EXPECT(ui().start_shown());
    click("Start with Empty");
    co_await settle();
    click("Begin it");
    co_await frames(6);
    EXPECT(!ui().start_shown());
    // It is there to be filled, so what there is to add is open.
    EXPECT(fake.title == "MalloySim - New scene");
    EXPECT(ui().shelf_open());
    click("Box");
    co_await settle();
    EXPECT(ui().selection() != no_id);
    EXPECT(shows("Not saved"));

    // One to try, with a question since something was made.
    key(ImGuiMod_Ctrl | ImGuiKey_N);
    co_await settle();
    click("Box stack");
    co_await settle();
    EXPECT(shows("Open Box stack and leave the change you made?"));
    click("Open it");
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - Box stack");
}

// The same in windows without room for the column beside it.
Script beginning_in_a_small_window()
{
    for (const auto& [w, h] : {std::pair{640.0F, 480.0F}, std::pair{400.0F, 600.0F},
                               std::pair{900.0F, 240.0F}, std::pair{320.0F, 200.0F}})
    {
        fake.width = w;
        fake.height = h;
        co_await frames(4);
        EXPECT(ui().start_shown());
        EXPECT(find("Start with Space").has_value());
        const ImRect button = *find("Start with Space");
        EXPECT(button.Min.x >= 0.0F && button.Max.x <= w);
        EXPECT(button.Min.y >= 0.0F && button.Max.y <= h);
        EXPECT(find("Menu").has_value());
    }
    fake.width = 1.0F;
    fake.height = 1.0F;
    co_await frames(4);
    fake.width = 480.0F;
    fake.height = 360.0F;
    co_await settle();
    // By keyboard alone.
    key(ImGuiKey_F6);
    key(ImGuiKey_F6);
    co_await settle();
    for (int i = 0; i < 40 && focused() != "Start with Space"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "Start with Space");
    key(ImGuiKey_Enter);
    co_await frames(6);
    EXPECT(fake.title == "MalloySim - The Sun and four planets");
}

// The script to start from goes into each kind of scene as it is, and the scene runs on.
bool first_scripts_work()
{
    bool good = true;
    const auto check = [&good](const malloy::scene::Scene& scene, const std::string& name) {
        malloy::scene::Timeline::Begun begun = malloy::scene::Timeline::begin(scene);
        if (!begun.run)
        {
            std::cerr << name << ": " << describe(begun.problems.front()) << '\n';
            good = false;
            return;
        }
        const malloy::script::Result result =
            malloy::script::run_script(viewer::first_script(scene), scene);
        std::string wrong = result.ok() ? "" : describe(result.errors.front());
        // No script makes tanks and pipes yet, and the one for them says so.
        const bool none = scene.science.settings.type == malloy::scenario::ScenarioType::Pipes;
        if (wrong.empty() && result.made.empty() != none)
        {
            wrong = "it makes nothing";
        }
        if (wrong.empty())
        {
            const malloy::script::Added added = add_to(*begun.run, result.made);
            wrong = added.ok() ? "" : describe(added.errors.front());
        }
        for (int i = 0; i < 20 && wrong.empty(); ++i)
        {
            wrong = begun.run->step().status == malloy::sim_core::StepStatus::Ok ? ""
                                                                                 : "a step failed";
        }
        if (!wrong.empty())
        {
            std::cerr << "first_script() for " << name << ": " << wrong << '\n';
            good = false;
        }
    };
    for (const malloy::scene::Beginning& beginning : malloy::scene::beginnings())
    {
        check(*malloy::scene::begin_with(beginning.id), std::string{beginning.id});
    }
    for (const fs::directory_entry& file : fs::directory_iterator{scenario_dir})
    {
        const auto loaded = malloy::scenario::load_scenario_file(file.path().string());
        const viewer::Playback::Begun begun =
            viewer::Playback::begin(loaded.scenario, std::nullopt, 0.0);
        if (begun.run) // a 3D one
        {
            check(begun.run->scene().start(), file.path().filename().string());
        }
    }
    for (const fs::directory_entry& file : fs::directory_iterator{MALLOY_SCENE_DIR})
    {
        const auto start = malloy::scene::open_scene_file(file.path().string()).file.record.start;
        if (start.science.settings.type == malloy::scenario::ScenarioType::Pipes)
        {
            // No script makes any of it yet, and the one that is there says so and runs.
            const malloy::script::Result result =
                malloy::script::run_script(viewer::first_script(start), start);
            good = good && result.ok() && result.made.empty() && result.output.size() == 1;
            continue;
        }
        check(start, file.path().filename().string());
    }
    return good;
}

// The picture of a file that changes is made again, and one of another size once that size
// stays. The old one is there until then, and goes when nobody asks.
bool pictures_follow(const std::filesystem::path& file)
{
    namespace fs = std::filesystem;
    const std::size_t before = fake.stills.size();
    fs::copy_file(fs::path{scenario_dir} / "box_stack.scn", file);
    bool good = true;
    const auto check = [&good](bool held, int line) {
        if (!held)
        {
            std::cerr << "pictures_follow failed at line " << line << '\n';
            good = false;
        }
    };
    viewer::Gallery gallery;
    const auto after = [&](int frames, int width) {
        std::uint64_t shown = 0;
        for (int i = 0; i < frames; ++i)
        {
            shown = gallery.of_file(file.string(), width, 52);
            gallery.draw_next([](viewer::Place) { return viewer::Detail::Full; });
        }
        return shown;
    };
    const std::uint64_t first = after(2, 88);
    check(first != 0 && after(40, 88) == first, __LINE__);
    fs::last_write_time(file, fs::last_write_time(file) + std::chrono::seconds{5});
    const std::uint64_t second = after(40, 88);
    check(second != 0 && second != first, __LINE__);
    check(fake.stills.size() == before + 1, __LINE__);
    for (int width = 90; width < 120; ++width)
    {
        check(after(1, width) == second, __LINE__); // while the window is pulled larger
    }
    check(after(20, 120) != second, __LINE__);
    check(fake.stills.size() == before + 1, __LINE__);
    for (int i = 0; i < 700; ++i)
    {
        gallery.draw_next([](viewer::Place) { return viewer::Detail::Full; });
    }
    check(gallery.size() == 0 && fake.stills.size() == before, __LINE__);
    return good;
}

int main()
{
    bool good = true;
    const auto check = [&good](const char* name, Script script, viewer::Options options = {}) {
        good = run(name, std::move(script), std::move(options)) && good;
    };
    viewer::Options short_run = with_file("inclined_orbits.scn", false);
    short_run.stop_at = 200;
    check("from_scenes_by_keyboard", from_scenes_by_keyboard());
    check("beginning_in_a_small_window", beginning_in_a_small_window());
    check("bar_by_mouse", bar_by_mouse(), with_file("inclined_orbits.scn"));
    check("command_line_plays", command_line_plays(), short_run);
    check("leaving_at_the_end", leaving_at_the_end(), short_run);
    check("going_back", going_back(), with_file("inclined_orbits.scn"));
    check("past_the_end", past_the_end(), short_run);
    check("rows_by_keyboard", rows_by_keyboard(), with_file("box_stack.scn"));
    check("reading_by_keyboard", reading_by_keyboard(), with_file("box_stack.scn"));
    check("selection", selection(), with_file("box_stack.scn"));
    check("finding_a_thing", finding_a_thing(), with_file("hard_sphere_gas.scn"));
    check("names_in_the_world", names_in_the_world(), with_file("inclined_orbits.scn"));
    check("following", following(), with_file("box_drop.scn"));
    check("looking_from", looking_from(), with_file("box_stack.scn"));
    check("replacing_a_run", replacing_a_run(), with_file("inclined_orbits.scn"));
    check("opening_files", opening_files(), with_file("box_stack.scn"));
    check("keyboard_everywhere", keyboard_everywhere(), with_file("inclined_orbits.scn"));
    check("camera_by_mouse", camera_by_mouse(), with_file("box_stack.scn"));
    check("space_on_a_control", space_on_a_control(), with_file("inclined_orbits.scn"));
    check("arriving_files", arriving_files(), with_file("inclined_orbits.scn"));
    check("reading_a_graph", reading_a_graph(), with_file("spring_tetrahedron.scn"));
    check("copying_a_thing", copying_a_thing(), with_file("box_stack.scn"));
    check("without_single_keys", without_single_keys(), with_file("inclined_orbits.scn"));
    check("look_of_the_world", look_of_the_world(), with_file("inclined_orbits.scn"));
    check("scaling", scaling(), with_file("box_stack.scn"));
    check("small_windows", small_windows(), with_file("box_stack.scn"));
    check("springs", springs(), with_file("spring_tetrahedron.scn"));
    check("editing_settings", editing_settings(), with_file("magnetic_helix.scn"));
    viewer::Options short_gas = with_file("hard_sphere_gas.scn");
    short_gas.stop_at = 7;
    check("limited_settings", limited_settings(), short_gas);
    check("changing_things", changing_things(), with_file("box_stack.scn"));
    check("typing_numbers", typing_numbers(), with_file("box_stack.scn"));
    check("tools_of_the_world", tools_of_the_world(), with_file("box_stack.scn"));
    check("hiding", hiding(), with_file("box_stack.scn"));
    check("hiding_in_space", hiding_in_space(), with_file("inclined_orbits.scn"));
    check("hiding_in_two_runs", hiding_in_two_runs(), with_file("box_stack.scn"));
    check("hiding_a_spring", hiding_a_spring(), with_file("spring_tetrahedron.scn"));
    check("hiding_the_floor", hiding_the_floor(), with_file("box_stack.scn"));
    check("tools_in_space", tools_in_space(), with_file("inclined_orbits.scn"));
    check("adding", adding(), with_file("box_stack.scn"));
    check("adding_in_a_small_window", adding_in_a_small_window(), with_file("box_stack.scn"));
    check("adding_in_space", adding_in_space(), with_file("inclined_orbits.scn"));
    check("building", building(), with_file("box_stack.scn"));

    const fs::path folder =
        fs::temp_directory_path() / ("malloy_gui_" + std::to_string(std::random_device{}()));
    fs::create_directories(folder);
    {
        std::ofstream{folder / "walker.scn"} << "type nbody3d\ndt 0.001\nsteps 2000\n"
                                                "output_every 500\ng 0\nsoftening 0\n"
                                                "body3 80 4.5e12 0 0 1 0 0\n"
                                                "body3 80 4500000000010 0 0 0 0 0\n";
        viewer::Options walker = with_file("");
        walker.path = (folder / "walker.scn").string();
        good = run("too_far_out", too_far_out(), walker) && good;
        good = run("saving", saving(), with_file("box_stack.scn"), scenario_dir, nullptr, true, {},
                   (folder / "kept").string()) &&
               good;
        good = run("saving_in_between", saving_in_between(), with_file("box_stack.scn"),
                   scenario_dir, nullptr, false, MALLOY_SCENE_DIR, (folder / "kept").string()) &&
               good;
        good = run("known_answers", known_answers(), with_file("hard_sphere_gas.scn"), scenario_dir,
                   nullptr, false, {}, (folder / "table").string()) &&
               good;
        viewer::Options transfer;
        transfer.path = std::string{MALLOY_SCENE_DIR} + "/orbit_transfer.mscene";
        transfer.paused = true;
        check("known_path", known_path(), transfer);
        check("nodes_tab", nodes_tab(), with_file("box_stack.scn"));
        check("map_of_nodes", map_of_nodes(), with_file("box_stack.scn"));
        check("nodes_by_keyboard", nodes_by_keyboard(), with_file("box_stack.scn"));
        viewer::Options satellites;
        satellites.path = std::string{MALLOY_SCENE_DIR} + "/satellites_from_nodes.mscene";
        satellites.paused = true;
        check("wrong_units", wrong_units(), satellites);
        check("nodes_and_the_world", nodes_and_the_world(), with_file("box_stack.scn"));
        check("pulling_wires", pulling_wires(), with_file("box_stack.scn"));
        check("own_node", own_node(), with_file("box_stack.scn"));
        check("own_formula", own_formula(), satellites);
        check("units_of_ends", units_of_ends(), satellites);
        check("typing_on_the_card", typing_on_the_card(), with_file("box_stack.scn"));
        const std::string own = (folder / "own").string();
        good = run("my_nodes", my_nodes(), with_file("box_stack.scn"), scenario_dir, nullptr,
                   false, {}, {}, own) &&
               good;
        good = run("my_nodes_later", my_nodes_later(), with_file("box_drop.scn"), scenario_dir,
                   nullptr, false, {}, {}, own) &&
               good;
        const std::string nested = (folder / "nested").string();
        good = run("nested_nodes", nested_nodes(), with_file("box_stack.scn"), scenario_dir, nullptr,
                   false, {}, {}, nested) &&
               good;
        good = run("nested_nodes_later", nested_nodes_later(), with_file("box_stack.scn"),
                   scenario_dir, nullptr, false, {}, {}, nested) &&
               good;
        good = run("node_file", node_file(), with_file("box_stack.scn"), scenario_dir, nullptr,
                   false, {}, (folder / "node.mnode").string()) &&
               good;
        viewer::Options tanks;
        tanks.path = std::string{MALLOY_SCENE_DIR} + "/water_two_tanks.mscene";
        tanks.paused = true;
        check("node_file_elsewhere", node_file_elsewhere((folder / "node.mnode").string()), tanks);
        check("node_file_first", node_file_first((folder / "node.mnode").string()),
              with_file("box_stack.scn"));
        check("graphs_of_a_scene", graphs_of_a_scene(), with_file("box_stack.scn"));
        check("nodes_of_another_scene", nodes_of_another_scene(), with_file("box_stack.scn"));
        check("narrow_nodes", narrow_nodes(), with_file("box_stack.scn"));
        check("script_tab", script_tab(), with_file("box_stack.scn"));
        good = run("writing_a_script", writing_a_script(folder.string()),
                   with_file("box_stack.scn"), scenario_dir, nullptr, true) &&
               good;
        check("endless_script", endless_script(folder.string()), with_file("box_stack.scn"));
        check("script_again", script_again(folder.string()), with_file("box_stack.scn"));
        check("unreadable_script", unreadable_script(folder.string()), with_file("box_stack.scn"));
        {
            auto file = malloy::scene::open_scene_file(transfer.path).file;
            file.record.start.units = malloy::scenario::Units::SI;
            file.prints.clear();
            file.checks.clear();
            good = malloy::scene::save_scene((folder / "si.mscene").string(), file, true).empty() &&
                   good;
        }
        check("script_of_another_scene", script_of_another_scene(folder.string()), transfer);
        {
            const auto begun = std::chrono::steady_clock::now();
            good = run("closing_while_it_runs", closing_while_it_runs(folder.string()),
                       with_file("box_stack.scn"), scenario_dir, nullptr, true) &&
                   good;
            const std::chrono::duration<double> taken = std::chrono::steady_clock::now() - begun;
            if (taken.count() > 4.0) // the limit for one script is 5
            {
                std::cerr << "closing_while_it_runs took " << taken.count() << " s\n";
                good = false;
            }
        }
        check("leaving_a_small_window", leaving_a_small_window(), with_file("box_stack.scn"));
        viewer::Options parted;
        {
            auto file = malloy::scene::open_scene_file(std::string{MALLOY_SCENE_DIR} +
                                                       "/car_over_a_hill.mscene")
                            .file;
            file.prints = {{20, 1234}};
            parted.path = (folder / "parted.mscene").string();
            good = malloy::scene::save_scene(parted.path, file, true).empty() && good;
            parted.paused = true;
        }
        check("a_parted_run", a_parted_run(), parted);
        viewer::Options late;
        {
            auto file = malloy::scene::open_scene_file(std::string{MALLOY_SCENE_DIR} +
                                                       "/car_over_a_hill.mscene")
                            .file;
            file.record.start.science.settings.steps = 50;
            file.checks.clear();
            file.prints.clear();
            file.tick = 55;
            late.path = (folder / "late.mscene").string();
            good = malloy::scene::save_scene(late.path, file, true).empty() && good;
            late.paused = true;
        }
        check("past_its_end", past_its_end(), late);
        viewer::Options road;
        road.path = std::string{MALLOY_SCENE_DIR} + "/car_over_a_hill.mscene";
        road.paused = true;
        check("a_road", a_road(), road);
        check("adding_to_a_road", adding_to_a_road(), road);
        viewer::Options water;
        water.path = std::string{MALLOY_SCENE_DIR} + "/water_two_tanks.mscene";
        water.paused = true;
        check("tanks_and_pipes", tanks_and_pipes(), water);
        water.path = std::string{MALLOY_SCENE_DIR} + "/water_house.mscene";
        check("a_house_with_water", a_house_with_water(), water);
        good = run("beginning", beginning(), {}, scenario_dir, nullptr, false,
                   MALLOY_SCENE_DIR) && good;
        good = run("beginning_with_water", beginning_with_water(), {}, scenario_dir, nullptr, false,
                   MALLOY_SCENE_DIR) && good;
        std::ofstream{folder / "stuck.mscene"}
            << "malloy_scene 1\nname \"Stuck\"\nunits SI\nlast_id 4\n\nscience 1 pipes \"Water\"\n"
               "object 2 in 1 tank \"Tank\" 1 1 0.5 0 0 0 0\n"
               "object 3 in 1 junction \"Meter\" 1 0.001 3 0\n"
               "object 4 in 1 pipe \"Pipe\" 2 0.05 3 0 2 0 0 1 0 0 0 0 0 0 2 1 1 0 0\n";
        water.path = std::string{MALLOY_SCENE_DIR} + "/water_rain_barrel.mscene";
        check("lab_of_water", lab_of_water(), water);
        water.path = (folder / "stuck.mscene").string();
        check("water_that_is_stuck", water_that_is_stuck(), water);
        good = run("scene_files", scene_files(), {}, scenario_dir, nullptr, false,
                   MALLOY_SCENE_DIR) &&
               good;
        good = pictures_follow(folder / "pictured.scn") && good;
        good = first_scripts_work() && good;
    }
    const auto with_text = [&folder](const char* name, const std::string& text) {
        std::ofstream{folder / name} << text;
        viewer::Options options;
        options.path = (folder / name).string();
        options.paused = true;
        return options;
    };
    {
        // A second body whose axes are longer than a number can be, so that the
        // picture has to leave it out, and frames of half a second, which is more than
        // one frame may catch up.
        viewer::Options slow = with_text(
            "far.scn", "type rigid3d\ndt 0.001\nsteps 100000\noutput_every 1000\n"
                       "rigid_body3d 1 1 1 1 0.5 0 0 0 0 0 0 0 0 0 0 0 0 0\n"
                       "rigid_body3d 1 1 1 1 1.7e308 5 0 0 0 0 0 0 0 0 0 0 0 0\n");
        slow.frame_time = 0.5;
        check("warnings", warnings(), slow);
    }
    // A body that leaves the range whose square is finite.
    check("failing_step", failing_step(),
          with_text("gone.scn", "type nbody3d\ndt 0.5\nsteps 2000\ng 0\n"
                                "body3 1.0 1.0e154 0.0 0.0 1.0e153 0.0 0.0\n"));
    // Two that fall onto each other at once, which leaves no moment to go back to.
    check("failing_at_once", failing_at_once(),
          with_text("collapse.scn", "type nbody3d\ndt 0.01\nsteps 2000\ng 1e300\n"
                                    "body3 1e10 -1 0 0 0 0 0\nbody3 1e10 1 0 0 0 0 0\n"));

    // Ctrl+Q ends the program in the middle of the script, which is the point.
    {
        viewer::Options missing;
        missing.path = "missing.scn";
        good = run("nothing_to_offer", nothing_to_offer(), missing, "no/such/folder", nullptr,
                   true) &&
               good;
    }

    // Whatever was pressed, the numbers are those of an untouched run.
    const auto same_as = [&good](const std::string& expected, const char* name) {
        if (clipboard != expected)
        {
            std::cerr << name << ": the interface changed the numbers:\n"
                      << clipboard << "--- and not:\n"
                      << expected;
            good = false;
        }
    };
    {
        const auto loaded = malloy::scenario::load_scenario_file(scenario_dir +
                                                                 "/magnetic_helix.scn");
        auto plain = malloy::scenario::make_charge3d_world(loaded.scenario);
        for (int i = 0; i < 1234; ++i)
        {
            good = plain.step().ok() && good;
        }
        check("busy_hands", busy_hands(), with_file("magnetic_helix.scn"));
        // The scene has a name for the charge where the file has its number.
        std::string expected = numbers_of(plain);
        const std::string by_number = "charge 0";
        expected.replace(expected.find(by_number), by_number.size(), "Charge 1");
        same_as(expected, "busy_hands");
    }
    {
        const std::string bodies = "type particles3d\nlattice3 3 3 3 1 0.1 1\n";
        check("a_changed_run", a_changed_run(), with_text("gas.scn", bodies));
        std::istringstream same{bodies +
                                "steps 60\noutput_every 20\nseed 18446744073709551615\n"
                                "gravity3 0 0 -1.5\nrestitution 0.5\n"
                                "wall_temperature min_x 2.5\n"};
        auto plain =
            malloy::scenario::make_particle3d_world(malloy::scenario::parse_scenario(same).scenario);
        for (int i = 0; i < 60; ++i)
        {
            good = plain.step().ok() && good;
        }
        same_as(numbers_of(plain), "a_changed_run");
    }
    {
        const auto loaded =
            malloy::scenario::load_scenario_file(scenario_dir + "/box_drop.scn");
        auto plain = malloy::scenario::make_rigid3d_world(loaded.scenario);
        for (int i = 0; i < 20; ++i)
        {
            if (i == 10)
            {
                auto settings = plain.settings();
                settings.gravity.z = -1.62;
                good = plain.set_settings(settings) == malloy::sim_core::StepStatus::Ok && good;
            }
            good = plain.step().ok() && good;
        }
        check("changing_gravity", changing_gravity(), with_file("box_drop.scn"));
        same_as(numbers_of(plain), "changing_gravity");
    }
    std::error_code ignored;
    fs::remove_all(folder, ignored);

    if (!good)
    {
        return 1;
    }
    std::cout << "malloy_viewer_gui_tests passed\n";
    return 0;
}
