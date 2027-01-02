// The viewer's interface, used from end to end (issue #81): the program's own
// loop, sessions, panels and dialogs run over a window that is not there. A
// script presses keys and moves the mouse, one thing a frame, and reads the
// text the panels drew. Nothing here needs a display or OpenGL.
//
// The program calls begin_interface() once a frame; that is where a script
// goes on. A script is a coroutine, so that a test reads from top to bottom.

#include <algorithm>
#include <array>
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
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>

#include <malloy/math/vec3.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>

#include "file_dialog.hpp"
#include "gui.hpp"
#include "program.hpp"
#include "window.hpp"

namespace
{
namespace fs = std::filesystem;
using malloy::scenario::Entity;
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
    viewer::Viewport viewport;
    viewer::FileDialogResult dialog{viewer::FileDialogResult::Unavailable};
    std::string dialog_path;
    int dialogs{0};
    bool full_look{false}; // whether this computer could draw it
    std::optional<viewer::WorldPicture> world; // the last one, when it was asked for
    float resolution{0.0F};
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

// The place after "Step 12 of 3000" in the run bar; npos when it does not say.
std::size_t progress(std::uint64_t* step = nullptr)
{
    const std::string& s = fake.text;
    for (std::size_t at = s.find("Step "); at != std::string::npos; at = s.find("Step ", at + 1))
    {
        const std::size_t number = at + 5;
        const std::size_t end = s.find_first_not_of("0123456789", number);
        if (end == std::string::npos || end == number || s.compare(end, 4, " of ") != 0)
        {
            continue;
        }
        if (step != nullptr)
        {
            *step = std::stoull(s.substr(number, end - number));
        }
        return s.find_first_not_of("0123456789", end + 4);
    }
    return std::string::npos;
}

std::uint64_t shown_step()
{
    std::uint64_t step = ~std::uint64_t{0};
    progress(&step);
    return step;
}

// Whether the run bar says that the run is in this state.
bool state_is(const std::string& state)
{
    std::size_t at = progress();
    if (at == std::string::npos)
    {
        return false;
    }
    at = fake.text.find_first_not_of(" \n", at);
    return at != std::string::npos && fake.text.compare(at, state.size(), state) == 0;
}

// The playback speed: the last word before the button that raises it.
std::string shown_speed()
{
    const std::size_t end = fake.text.find(" [ + ]");
    const std::size_t from = end == std::string::npos ? end : fake.text.rfind(' ', end - 1);
    return from == std::string::npos ? "" : fake.text.substr(from + 1, end - from - 1);
}

viewer::Interface& ui()
{
    return fake.program->gui;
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
            for (const Item& item : fake.items)
            {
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
    return fake.failed || fake.script->done();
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
void start_interface() {}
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

bool can_draw_world()
{
    return fake.full_look;
}

double present(const Shot& shot, const Viewport& viewport, Rgb, bool, std::vector<std::uint8_t>*)
{
    ImGuiContext& g = *ImGui::GetCurrentContext();
    fake.text = g.LogBuffer.c_str();
    std::erase(fake.text, '\r'); // the toolkit ends a line in two characters on Windows
    g.LogBuffer.clear(); // so that finishing the log leaves the clipboard alone
    ImGui::LogFinish();
    ImGui::Render();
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
    // The tabs, which do not tell the hooks their names.
    for (int i = 0; i < g.TabBars.GetMapSize(); ++i)
    {
        ImGuiTabBar* bar = g.TabBars.TryGetMapData(i);
        if (bar == nullptr || bar->CurrFrameVisible < g.FrameCount)
        {
            continue;
        }
        for (ImGuiTabItem& tab : bar->Tabs)
        {
            for (const auto& [id, rect] : fake.rects)
            {
                if (id == tab.ID)
                {
                    const std::string name = ImGui::TabBarGetTabName(bar, &tab);
                    fake.items.push_back(Item{rect, name.substr(0, name.find("##"))});
                    break;
                }
            }
        }
    }
    fake.camera = shot.camera;
    fake.world = shot.world != nullptr ? std::optional<WorldPicture>{*shot.world} : std::nullopt;
    fake.resolution = shot.resolution;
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
} // namespace viewer

namespace
{
std::string clipboard;

// Runs the program with these options until the script ends, or, when `quits`,
// until the program does in the middle of it. Returns whether every EXPECT held,
// and what the program printed in `printed`.
bool run(const char* name, Script script, viewer::Options options = {},
         const std::string& templates = scenario_dir, std::string* printed = nullptr,
         bool quits = false)
{
    fake = FakeWindow{};
    fake.script = &script;
    clipboard.clear();
    if (!options.frame_time)
    {
        options.frame_time = 1.0 / 60.0;
    }
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    io.Fonts->AddFontDefaultVector();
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
        viewer::Program program{options, viewer::Interface{templates}};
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

// The first screen, and from there to a running scenario with the keyboard only.
Script from_picker_by_keyboard()
{
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(shows("No scenario loaded"));
    EXPECT(shows("{ Search by name or description }"));
    // The first scenario is chosen from the start, with what it shows beside it.
    EXPECT(ui().picker().chosen() != nullptr);
    EXPECT(ui().picker().chosen()->file_name == "inclined_orbits.scn");
    EXPECT(shows("Kind Gravity, 3D"));
    EXPECT(shows("Objects 3 bodies"));
    EXPECT(shows("Length 12000 steps, 12 T"));
    EXPECT(!shows("Seed"));
    // The search field has the focus.
    type("gyro");
    co_await settle();
    EXPECT(ui().picker().search() == "gyro");
    EXPECT(ui().picker().rows().size() == 2);
    key(ImGuiKey_Tab); // the 2D box
    key(ImGuiKey_Tab); // the list
    key(ImGuiKey_DownArrow);
    co_await settle();
    EXPECT(ui().picker().chosen() != nullptr);
    EXPECT(ui().picker().chosen()->file_name == "gyroscope.scn");
    EXPECT(shows("Kind Rigid bodies, 3D"));
    key(ImGuiKey_Enter);
    co_await frames(6);

    // Loaded: ready, at step 0 and paused, with the focus on Play.
    EXPECT(!ui().picker_open());
    EXPECT(shows("Gyroscope Rigid bodies gyroscope.scn"));
    EXPECT(state_is("Ready"));
    EXPECT(shown_step() == 0);
    EXPECT(focused() == "Play");
    EXPECT(fake.title == "MalloySim - Gyroscope");
    co_await frames(20);
    EXPECT(shown_step() == 0);

    // Space plays and pauses, though the button it was on is now disabled.
    key(ImGuiKey_Space);
    co_await frames(10);
    EXPECT(state_is("Running"));
    EXPECT(shown_step() > 0);
    EXPECT(focused() == "Pause");
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(state_is("Paused"));
    const std::uint64_t at = shown_step();
    co_await frames(10);
    EXPECT(shown_step() == at);
    EXPECT(focused() == "Play");
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_step() == at + 1);
    EXPECT(shows("at step " + std::to_string(at + 1)));
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(state_is("Ready"));
    EXPECT(shown_step() == 0);
}

// Every button of the run bar with the mouse.
Script run_bar_by_mouse()
{
    co_await settle();
    EXPECT(!ui().picker_open());
    EXPECT(state_is("Ready"));
    EXPECT(shows("Step 0 of 12000"));
    EXPECT(shows("Fixed timestep 0.001 T"));
    EXPECT(shows("Time 0.000 T")); // as many digits as the timestep has
    EXPECT(!shows("Seed"));
    EXPECT(shows("Units: normalized"));
    EXPECT(shows("Press Play, or Space, to start"));
    click("Step");
    co_await settle();
    EXPECT(shown_step() == 1);
    EXPECT(state_is("Paused"));
    EXPECT(shows("Time 0.001 T"));
    EXPECT(!shows("to start"));
    EXPECT(!find("Pause")); // one button plays and pauses
    click("Play");
    co_await frames(30);
    EXPECT(state_is("Running"));
    EXPECT(shown_step() > 300);
    click("Step"); // disabled while it runs
    click("Pause");
    co_await settle();
    EXPECT(state_is("Paused"));

    // Speed: powers of two to either end, where the button stops.
    for (int i = 0; i < 8; ++i)
    {
        click("-");
    }
    co_await settle();
    EXPECT((shown_speed() == "1/64x"));
    for (int i = 0; i < 7; ++i)
    {
        click("+");
    }
    co_await settle();
    EXPECT((shown_speed() == "2x"));
    key(ImGuiKey_RightBracket);
    co_await settle();
    EXPECT((shown_speed() == "4x"));
    key(ImGuiKey_LeftBracket);
    key(ImGuiKey_LeftBracket);
    co_await settle();
    EXPECT((shown_speed() == "1x"));

    // Reset while it runs: paused at step 0, and the speed is kept.
    key(ImGuiKey_RightBracket);
    click("Play");
    co_await frames(5);
    click("Reset");
    co_await frames(10);
    EXPECT(state_is("Ready"));
    EXPECT(shown_step() == 0);
    EXPECT((shown_speed() == "2x"));
}

// A file on the command line plays at once; the end of a run says so.
Script command_line_plays()
{
    co_await frames(5);
    EXPECT(state_is("Running"));
    EXPECT(shown_step() > 0);
    co_await frames(30);
    EXPECT(state_is("Finished"));
    EXPECT(shows("Reset starts it again."));
    EXPECT(shown_step() == 200);
    EXPECT(shows("at step 200"));
    key(ImGuiKey_Space);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_step() == 200);
    // Nothing is lost by loading another one now, so nothing is asked.
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    ui().request(scenario_dir + "/box_stack.scn");
    co_await frames(5);
    EXPECT(shows("Box stack Rigid bodies box_stack.scn"));
    EXPECT(state_is("Ready"));
}

// The run ends under the button that the keyboard is on. It can be used no more,
// and the Tab key still leads from it to the one that can.
Script ending_under_the_focus()
{
    co_await settle();
    EXPECT(focused() == "Play");
    key(ImGuiKey_Space);
    co_await frames(30);
    EXPECT(state_is("Finished"));
    EXPECT(focused() == "Play");
    key(ImGuiKey_Space);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(state_is("Finished"));
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Reset"); // past Step, which cannot be used either
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(state_is("Ready"));
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Play");

    // A button that cannot be used has no claim to the space bar.
    for (int i = 0; i < 5; ++i)
    {
        key(ImGuiKey_LeftBracket);
    }
    for (int i = 0; i < 40 && focused() != "-"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "-");
    key(ImGuiKey_Enter); // to the slowest
    co_await settle();
    EXPECT((shown_speed() == "1/64x"));
    EXPECT(focused() == "-");
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(state_is("Running"));
}

// How far down a panel that scrolls is, from 0 to 1; -1 when it is not there or
// has nothing to scroll.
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

// Every row of numbers can be brought into sight with the arrow keys.
Script rows_by_keyboard()
{
    co_await settle();
    key(ImGuiMod_Shift | ImGuiKey_F6);
    key(ImGuiMod_Shift | ImGuiKey_F6);
    co_await settle();
    for (int i = 0; i < 60 && focused() != "Copy"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "Copy");
    EXPECT(scrolled("readout rows") == 0.0F);
    for (int i = 0; i < 30 && scrolled("readout rows") < 0.999F; ++i)
    {
        key(ImGuiKey_DownArrow);
        co_await settle();
    }
    EXPECT(scrolled("readout rows") > 0.999F);
    // A row name has no use for the space bar, which still plays.
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(state_is("Running"));
    key(ImGuiKey_Space);
    co_await settle();
}

// The same in the smallest window, where the parts of a vector stand under each
// other: the last of them comes into sight, and not its label alone.
Script narrow_rows_by_keyboard()
{
    fake.width = 480.0F;
    fake.height = 360.0F;
    co_await settle();
    ui().select(Entity{EntityKind::Body, 0});
    click("Inspector");
    co_await settle();
    for (int i = 0; i < 80 && scrolled("Right panel") < 0.999F; ++i)
    {
        key(ImGuiKey_DownArrow);
        co_await settle();
    }
    EXPECT(scrolled("Right panel") > 0.999F);
}

// What a low window cuts off in the picker and in Help is reached with the keys.
Script reading_by_keyboard()
{
    fake.width = 480.0F;
    fake.height = 360.0F;
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    EXPECT(scrolled("details") == 0.0F);
    EXPECT(focused() == "##search");
    for (int i = 0; i < 3; ++i) // the checkbox, the list, the details
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    key(ImGuiKey_DownArrow);
    co_await settle();
    EXPECT(scrolled("details") > 0.0F);
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(scrolled("details") > 0.999F);
    key(ImGuiKey_Enter); // the text has nothing in it to go into
    co_await settle();
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Open file...");
    key(ImGuiKey_Escape);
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
}

// The bottom panel folds and unfolds with nothing loaded too, and a scenario
// that is loaded after that has the focus where it belongs.
Script folding_an_empty_panel()
{
    fake.height = 590.0F;
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    key(ImGuiKey_Tab); // nothing had the focus before the picker, nor has it now
    co_await settle();
    EXPECT(focused() == "Scenarios");
    for (int i = 0; i < 40 && focused() != "Expand"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "Expand");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().layout().bottom_open);
    EXPECT(focused() == "Collapse");
    ui().request(scenario_dir + "/box_stack.scn");
    co_await frames(6);
    EXPECT(focused() == "Play");
}

// Selecting: with a click in the view, in the list, and with the arrows; what
// the inspector then says; and what clears it.
Script selection()
{
    co_await settle();
    EXPECT(shows("Click an object in the view, or choose one in the Objects list, to see its numbers."));
    const viewer::Rect view = ui().view();
    // The middle box of the stack is in the middle of the fitted view.
    click_at(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    co_await settle();
    EXPECT(ui().selection().has_value());
    EXPECT(ui().selection()->kind == EntityKind::Body);
    EXPECT(shows("Position (world)"));
    EXPECT(shows("Collision shape"));
    const Entity first = *ui().selection();

    // It outlives steps and a reset, and the rows are of the current step.
    key(ImGuiKey_N);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(ui().selection() == std::optional<Entity>{first});
    EXPECT(shows("at step 2"));
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(ui().selection() == std::optional<Entity>{first});

    // A drag orbits and is not a click, also when it ends on an object.
    const viewer::CameraSetup before = fake.camera;
    mouse_to(view.x + view.w * 0.2F, view.y + view.h * 0.5F);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(view.x + view.w * 0.4F, view.y + view.h * 0.5F);
    mouse_to(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(std::memcmp(before.position, fake.camera.position, sizeof before.position) != 0);
    EXPECT(ui().selection() == std::optional<Entity>{first});

    // Empty space clears it, and so does Esc.
    click_at(view.x + view.w * 0.9F, view.y + 20.0F);
    co_await settle();
    EXPECT(!ui().selection());
    click_at(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    co_await settle();
    EXPECT(ui().selection().has_value());
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().selection());

    // The list: its heading is no object, the rows are, and the arrows move. A
    // list that is all in sight has nothing to search it with.
    EXPECT(!find("##index"));
    const viewer::Rect left = ui().layout().left;
    const float list_top = left.y + 8 + 16 + 6; // the name of the panel above it
    click_at(left.x + 60, list_top + 13);
    co_await settle();
    EXPECT(!ui().selection());
    click_at(left.x + 60, list_top + 26 + 13);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 0}}));
    key(ImGuiKey_DownArrow);
    key(ImGuiKey_DownArrow);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 2}}));
    key(ImGuiKey_DownArrow); // over the next heading
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Plane, 0}}));
    EXPECT(shows("Plane offset"));
    key(ImGuiKey_DownArrow); // the end
    key(ImGuiKey_Home);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 0}}));
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Plane, 0}}));

    // The copied text is complete: a name, the step and full precision.
    click("Copy"); // the last one made, which is the readouts'
    co_await settle();
    EXPECT(clipboard.find("Step 0\n") == 0);
    EXPECT(clipboard.find("Total energy") != std::string::npos);
}

// A long list is searched by number, and Enter takes what was found.
Script finding_an_object()
{
    co_await settle();
    click("##index");
    type("1");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 1}}));
    click("##index");
    key(ImGuiKey_End);
    type("77");
    co_await settle();
    EXPECT(shows("Warning: no object has the number 177."));
}

// The camera on an object that moves: it stays on it until something else is
// asked for, and Auto-fit and following give way to each other.
Script following()
{
    co_await settle();
    EXPECT(!find("Follow"));
    ui().select(Entity{EntityKind::Body, 0});
    co_await settle();
    EXPECT(shows("[x] Auto-fit"));
    click("Follow");
    co_await settle();
    EXPECT(shows("[x] Follow"));
    EXPECT(shows("[ ] Auto-fit"));
    click("Play");
    co_await frames(200);
    click("Pause");
    co_await settle();
    // In the middle of the view is the body: a click there finds it again.
    ui().select(std::nullopt);
    const viewer::Rect view = ui().view();
    click_at(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 0}}));
    EXPECT(shows("[ ] Follow")); // letting go of the object ended it
    click("Follow");
    co_await settle();
    click("Auto-fit");
    co_await settle();
    EXPECT(shows("[x] Auto-fit"));
    EXPECT(shows("[ ] Follow"));
    click("Follow");
    co_await settle();
    click("Fit");
    co_await settle();
    EXPECT(shows("[ ] Follow"));
    EXPECT(shows("[ ] Auto-fit"));
}

// The standard views, from the menu and by key.
Script looking_from()
{
    co_await settle();
    click("Look from");
    co_await settle();
    click("Top");
    co_await settle();
    const auto across = [] {
        return std::hypot(fake.camera.position[0],
                          fake.camera.position[1]);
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
    EXPECT(shows("[x] Auto-fit")); // the side it is seen from is not the fit
}

// A step is asked for 60 times a second while the camera and the panels are
// used; the states are a plain loop's (the report lines are compared).
Script busy_hands()
{
    co_await settle();
    const viewer::Rect view = ui().view();
    std::mt19937 random{81};
    const auto pick = [&random](float low, float high) {
        return std::uniform_real_distribution<float>{low, high}(random);
    };
    for (int i = 0; i < 120; ++i)
    {
        switch (random() % 8)
        {
        case 0:
        case 1:
            click(find("Play") ? "Play" : "Pause");
            break;
        case 2:
            click("Step");
            break;
        case 3:
            click_at(pick(view.x, view.x + view.w), pick(view.y + 50, view.y + view.h - 60));
            break;
        case 4:
            click(find("Collapse") ? "Collapse" : "Expand");
            break;
        case 5:
            click(random() % 2 == 0 ? "Scenario" : "Inspector");
            break;
        case 6:
            fake.input.emplace_back([] { ImGui::GetIO().AddMouseWheelEvent(0, 1); });
            break;
        default:
            click(random() % 2 == 0 ? "+" : "-");
            break;
        }
        co_await settle();
    }
    if (!state_is("Running"))
    {
        click("Play");
    }
    co_await frames(3);
    while (!state_is("Finished"))
    {
        EXPECT(fake.program->frames < 60000);
        if (state_is("Paused") || state_is("Ready"))
        {
            click("Play");
        }
        key(ImGuiKey_RightBracket);
        co_await settle();
    }
}

// Opening another scenario over a run that is under way: the question, "no",
// "yes", and a file that will not load.
Script replacing_a_run()
{
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(state_is("Running"));
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(state_is("Paused")); // opening it pauses
    const std::uint64_t at = shown_step();
    click("Cancel");
    co_await frames(10);
    EXPECT(!ui().picker_open());
    EXPECT(state_is("Paused")); // and closing it does not play
    EXPECT(shown_step() == at);

    // A bad file: the reason is in the picker, and the run is as it was.
    ui().request("no/such/file.scn");
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(shows("Error: file.scn could not be loaded"));
    click("Copy error");
    co_await settle();
    EXPECT(clipboard.find("file.scn could not be loaded\n") == 0);
    click("Dismiss");
    co_await settle();
    EXPECT(!shows("could not be loaded"));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().picker_open());
    EXPECT(shown_step() == at);
    EXPECT(shows("Inclined orbits Gravity inclined_orbits.scn"));

    // A good one asks first, and the safe answer has the focus.
    const std::string question =
        "Load Box stack and discard the current run at step " + std::to_string(at) + "?";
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
    EXPECT(shows("Inclined orbits Gravity inclined_orbits.scn"));
    ui().select(Entity{EntityKind::Body, 2});
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    click("Load scenario");
    co_await frames(6);
    EXPECT(shows("Box stack Rigid bodies box_stack.scn"));
    EXPECT(state_is("Ready"));
    EXPECT((shown_speed() == "1x"));
    EXPECT(!ui().selection());
    EXPECT(focused() == "Play");

    // From the picker the question stands on top of it.
    click("Step");
    click("Scenarios");
    co_await settle();
    EXPECT(ui().picker_open());
    type("helix"); // the first that fits is chosen, and Enter loads it at once
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Load Magnetic helix and discard the current run at step 1?"));
    EXPECT(focused() == "Cancel");
    key(ImGuiKey_Escape); // only the question
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(ui().picker().waiting() == nullptr);
    click("Load scenario");
    co_await settle();
    EXPECT(ui().picker().waiting() != nullptr);
    click("Load scenario"); // the question's own, which is on top
    co_await frames(6);
    EXPECT(shows("Magnetic helix Charges magnetic_helix.scn"));
}

// Files from outside: the system's dialog, the path field, and the mouse.
Script opening_files()
{
    co_await settle();
    fake.dialog = viewer::FileDialogResult::Canceled;
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    EXPECT(fake.dialogs == 1);
    EXPECT(ui().picker_open() == false);
    fake.dialog = viewer::FileDialogResult::Chosen;
    fake.dialog_path = scenario_dir + "/spring_tetrahedron.scn";
    click("Open...");
    co_await frames(6);
    EXPECT(fake.dialogs == 2);
    EXPECT(shows("Spring tetrahedron Springs spring_tetrahedron.scn"));

    fake.dialog = viewer::FileDialogResult::Unavailable;
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    EXPECT(ui().path_open());
    EXPECT(shows("Type or paste the path of the file"));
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
    EXPECT(shows("Magnetic helix Charges magnetic_helix.scn"));

    fake.dropped = {scenario_dir + "/box_stack.scn", scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(shows("Drop one scenario file at a time."));
    EXPECT(shows("Magnetic helix Charges magnetic_helix.scn"));
    fake.dropped = {scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(shows("This is a 2D scenario (type nbody)."));
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await frames(6);
    EXPECT(shows("Box stack Rigid bodies box_stack.scn"));
    EXPECT(!ui().picker_open());
}

// A file on the command line that will not load opens the picker with why; and
// a folder without templates says so.
Script nothing_to_offer()
{
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(shows("Error: missing.scn could not be loaded"));
    EXPECT(shows("No scenario files were found in "));
    EXPECT(shows("No scenario loaded. Choose a scenario to begin."));
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().picker_open());
    // With nothing loaded the run controls do nothing.
    click("Play");
    click("Step");
    click("Reset");
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shows("No scenario loaded. Choose a scenario to begin."));
    key(ImGuiMod_Ctrl | ImGuiKey_Q);
    co_await frames(3); // and here the program ends, which run() is told to expect
}

// Moving with the keyboard: panels with F6, controls with Tab, and the camera.
Script keyboard_everywhere()
{
    co_await settle();
    // Every control of the window can be reached with Tab, in reading order,
    // and the last leads back to the first.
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
        "Scenarios", "Open...",   "View", "Help",      "Play",     "Step",      "Reset",
        "-",         "+",         "Fit",  "Look from", "Auto-fit", "Trails",    "Inspector",
        "Scenario",  "Copy",      "plot", "Collapse"};
    // Play has the focus after a load, so the walk starts behind it.
    for (const std::string& label : order)
    {
        if (place(label) == last)
        {
            report() << "Tab never reaches " << label << '\n';
        }
        EXPECT(place(label) != last);
    }
    EXPECT(place("Fit") < place("Inspector"));
    EXPECT(place("Inspector") < place("Copy"));
    EXPECT(place("Copy") < place("plot"));
    EXPECT(shown_step() == 0); // walking around presses nothing

    // F6 goes round the panels and back.
    click("Scenarios");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().picker_open());
    key(ImGuiKey_F6);
    key(ImGuiKey_F6);
    co_await frames(4);
    // In the 3D view: the arrows step and move the camera, not the focus.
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
    EXPECT(state_is("Running"));
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(state_is("Paused"));
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Inspector");
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Copy");
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Scenarios");
    key(ImGuiKey_Tab); // and back again, from one panel into another
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Scenarios");
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() != "Scenarios" && focused() != "Open...");
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Scenarios");
    key(ImGuiMod_Shift | ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Copy");
    // Folding the panel away and back keeps the focus on the control, though it
    // stands in another place each time.
    for (int i = 0; i < 20 && focused() != "Collapse"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "Collapse");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!ui().layout().bottom_open);
    EXPECT(focused() == "Expand");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().layout().bottom_open);
    EXPECT(focused() == "Collapse");
    // Where the readouts and the plot have no room beside each other they are
    // tabs, and the arrows move between those.
    fake.width = 1100.0F;
    co_await settle();
    key(ImGuiMod_Shift | ImGuiKey_F6);
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Readouts");
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(focused() == "Plot");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Latest: "));
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(focused() == "Collapse");
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(focused() == "Plot");
    EXPECT(ui().trails());
    key(ImGuiKey_T);
    co_await settle();
    EXPECT(!ui().trails());
    key(ImGuiKey_T);

    // Help opens over it all and gives the focus back.
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(ui().help_open());
    EXPECT(shows("Half and twice the playback speed"));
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
    co_await settle();
    EXPECT(shown_step() == at);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().help_open());
    EXPECT(focused() == "Plot");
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

// The camera with the mouse: orbit, pan, zoom, and the two controls for its fit.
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

    // The wheel: up is closer, and with Auto-fit on the fit then lets go.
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
    EXPECT(!ui().selection());

    // Refit brings it back; Auto-fit is a switch.
    click("Fit");
    co_await settle();
    EXPECT(std::hypot(fake.drawn[0] - before[0], fake.drawn[1] - before[1]) < 1e-4 * far);
    const bool fitting = shows("[x] Auto-fit");
    click("Auto-fit");
    co_await settle();
    EXPECT(shows("[x] Auto-fit") != fitting);
    key(ImGuiKey_A);
    co_await settle();
    EXPECT(shows("[x] Auto-fit") == fitting);
}

// Space belongs to the control that has the focus, in the view's panel too.
Script space_on_a_control()
{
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
    EXPECT(state_is("Ready"));
    EXPECT(shown_step() == 0);
    // Keys that are text in a field are nothing else.
    click("Scenario");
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
    EXPECT((shown_speed() == "1x"));
}

// A file that arrives while a dialog is open or the run plays: one dialog at a
// time, the run waits, and every answer works.
Script arriving_files()
{
    co_await settle();
    click("Step");
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(ui().help_open());
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await settle();
    EXPECT(!ui().help_open());
    EXPECT(shows("discard the current run at step 1?"));
    click("Load scenario");
    co_await frames(6);
    EXPECT(shows("Box stack Rigid bodies box_stack.scn"));

    // Over the path field.
    click("Step");
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    EXPECT(ui().path_open());
    fake.dropped = {scenario_dir + "/inclined_orbits.scn"};
    co_await settle();
    EXPECT(!ui().path_open());
    click("Load scenario");
    co_await frames(6);
    EXPECT(shows("Inclined orbits Gravity inclined_orbits.scn"));

    // While it plays: the question names a step that stands still.
    click("Play");
    co_await frames(10);
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await settle();
    EXPECT(state_is("Paused"));
    const std::string question =
        "discard the current run at step " + std::to_string(shown_step()) + "?";
    co_await frames(5);
    EXPECT(shows(question));
    click("Cancel");
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(state_is("Running"));
    // Several at once are refused, and that pauses it too.
    fake.dropped = {scenario_dir + "/box_stack.scn", scenario_dir + "/box_drop.scn"};
    co_await settle();
    EXPECT(shows("Drop one scenario file at a time."));
    EXPECT(state_is("Paused"));
    key(ImGuiKey_Escape);
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(state_is("Running"));
    // And one that cannot be loaded opens the picker over a paused run.
    fake.dropped = {scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(state_is("Paused"));
    key(ImGuiKey_Escape);
    co_await settle();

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

// What the plot shows, and its samples with the keyboard and the mouse.
Script reading_a_plot()
{
    co_await settle();
    for (int i = 0; i < 4; ++i)
    {
        key(ImGuiKey_N);
    }
    co_await settle();
    EXPECT(shows("{ Total energy }"));
    EXPECT(shows("at step 4"));
    const ImRect first = *find("plot"); // the choice of the quantity is right above it
    click_at(first.Min.x + 150.0F, first.Min.y - 36.0F);
    co_await settle();
    click("Kinetic energy");
    co_await settle();
    EXPECT(shows("{ Kinetic energy }"));
    EXPECT(!shows("{ Total energy }"));

    // From the choice of the quantity, Tab leads to the plot.
    for (int i = 0; i < 40 && focused() != "plot"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "plot");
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

    // The words are inside the window, at the last sample too.
    EXPECT(tooltip_inside());
    fake.width = 500.0F;
    co_await settle();
    click("Plot");
    co_await settle();
    for (int i = 0; i < 40 && focused() != "plot"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(shows("Step 4, time 0.04: "));
    EXPECT(tooltip_inside());
    fake.width = 1280.0F;
    co_await settle();

    // With the mouse: what is under the pointer, also after a click. The arrow
    // keys then work at once, from where they were: the latest.
    const ImRect plot = *find("plot");
    click_at(plot.GetCenter().x, plot.GetCenter().y);
    co_await settle();
    EXPECT(shows("Step 2, time 0.02: "));
    mouse_to(plot.Min.x + 90.0F, plot.GetCenter().y);
    co_await settle();
    EXPECT(shows("Step 0, time 0: "));
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shows("Step 3, time 0.03: "));

    // Another scenario starts at its own latest sample.
    ui().request(scenario_dir + "/magnetic_helix.scn");
    co_await settle();
    click("Load scenario");
    co_await frames(6);
    for (int i = 0; i < 9; ++i)
    {
        key(ImGuiKey_N);
    }
    co_await settle();
    for (int i = 0; i < 40 && focused() != "plot"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(shows("Step 9, time "));
    key(ImGuiKey_N); // and stays on the latest, until an arrow key leaves it
    co_await settle();
    EXPECT(shows("Step 10, time "));
    key(ImGuiKey_LeftArrow);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shows("Step 9, time "));
    // The setting for single keys stands in the help as well.
    key(ImGuiKey_F1);
    co_await settle();
    click("Single-key shortcuts (the ones above)");
    co_await settle();
    EXPECT(!ui().single_keys());
}

// What the inspector copies: the object, the step and its values.
Script copying_an_object()
{
    co_await settle();
    key(ImGuiKey_N);
    ui().select(Entity{EntityKind::Body, 1});
    co_await settle();
    click("Collapse"); // leaves the inspector's button as the only one
    co_await settle();
    click("Copy");
    co_await settle();
    EXPECT(clipboard.find("Body 1, step 1\n") == 0);
    EXPECT(clipboard.find("Position (world)") != std::string::npos);
    EXPECT(clipboard.find("Total energy") == std::string::npos);
}

// A display that cannot keep up, and a picture that cannot hold everything.
Script warnings()
{
    co_await settle();
    EXPECT(shows("Warning: "));
    EXPECT(shows(" drawing items are left out, because their values are not finite"));
    EXPECT(!shows("Running behind"));
    click("Play");
    co_await frames(3);
    EXPECT(state_is("Running behind"));
}

// Turning the single keys off leaves every function, and only the keys go.
Script without_single_keys()
{
    co_await settle();
    click("View");
    co_await settle();
    click("Single-key shortcuts");
    co_await settle();
    EXPECT(!ui().single_keys());
    key(ImGuiKey_Escape);
    co_await settle();
    for (const ImGuiKey k : {ImGuiKey_N, ImGuiKey_R, ImGuiKey_RightBracket, ImGuiKey_T,
                             ImGuiKey_A, ImGuiKey_F, ImGuiKey_Space})
    {
        key(k);
    }
    co_await settle();
    EXPECT(shown_step() == 0);
    EXPECT(state_is("Ready"));
    EXPECT((shown_speed() == "1x"));
    EXPECT(ui().trails());
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    co_await settle();
    EXPECT(ui().ui_percent() == 125);
    click("Trails");
    co_await settle();
    EXPECT(!ui().trails());
}

// The look of the world: the full one where the computer can draw it, less of it
// when that takes too long, and whatever the person says.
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

    click("View");
    co_await settle();
    click("Full");
    co_await settle();
    EXPECT(fake.world.has_value());
    co_await frames(80); // however slow it gets
    EXPECT(fake.world.has_value());
    EXPECT(fake.resolution == 1.0F);
    click("Points at true size");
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
    EXPECT(ui().layout().left.w == 300.0F);
    EXPECT(find("Play")->GetHeight() >= 48.0F);
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    co_await settle();
    EXPECT(ui().ui_percent() == 150);
    EXPECT(ui().scale() == 2.25F);
    EXPECT(find("Play")->GetHeight() >= 72.0F);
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
    EXPECT(ui().layout().left.w == 300.0F); // nothing has built up
    EXPECT(find("Play")->GetHeight() < 49.0F);
    // To another display while it runs.
    fake.scale = 1.0F;
    co_await settle();
    EXPECT(ui().layout().left.w == 200.0F);
    // Every control is big enough to hit.
    for (const Item& item : fake.items)
    {
        if (item.label == "Play" || item.label == "Auto-fit" || item.label == "Collapse" ||
            item.label == "-")
        {
            EXPECT(item.rect.GetHeight() >= 32.0F && item.rect.GetWidth() >= 24.0F);
        }
    }
}

// Small windows: nothing is lost, only moved.
Script small_windows()
{
    fake.width = 800.0F;
    fake.height = 560.0F;
    co_await settle();
    EXPECT(ui().layout().objects_in_right);
    EXPECT(!ui().layout().bottom_open);
    EXPECT(!shows("at step"));
    click("Objects");
    co_await settle();
    EXPECT(ui().layout().left.empty());
    const viewer::Rect panel = ui().layout().right;
    click_at(panel.x + 60.0F, panel.y + 8 + 32 + 6 + 26 + 13); // tabs, heading, first row
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 0}}));
    // No room at all to open the panel in: no control that would do nothing.
    fake.height = 200.0F;
    co_await settle();
    EXPECT(!find("Expand"));
    fake.height = 560.0F;
    co_await settle();
    click("Expand");
    co_await settle();
    EXPECT(ui().layout().bottom_open);
    EXPECT(shows("at step 0"));
    // The run bar wraps, so every control of it is inside the window.
    const std::array widths{1280.0F, 800.0F, 640.0F, 480.0F, 360.0F};
    for (const float width : widths)
    {
        fake.width = width;
        co_await frames(4);
        for (const char* label :
             {"Scenarios", "Open...", "View", "Help", "Play", "Step", "Reset", "-", "+"})
        {
            const std::optional<ImRect> rect = find(label);
            EXPECT(rect.has_value());
            EXPECT(rect->Max.x <= width);
            EXPECT(rect->Max.y <= ui().layout().run_bar.h);
        }
    }
    const std::array sizes{std::pair{1.0F, 1.0F}, std::pair{50.0F, 900.0F},
                           std::pair{900.0F, 50.0F}, std::pair{1280.0F, 720.0F}};
    for (const auto& [w, h] : sizes)
    {
        fake.width = w;
        fake.height = h;
        co_await frames(4);
    }
    EXPECT(state_is("Ready"));
    // Panels can be hidden, and dragged to another size.
    click("View");
    co_await settle();
    click("Objects");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(ui().layout().left.empty());
    const viewer::Rect edge = ui().layout().right_splitter;
    const float was = ui().layout().right.w;
    mouse_to(edge.x + edge.w / 2, edge.y + edge.h / 2);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(edge.x + edge.w / 2 - 50, edge.y + edge.h / 2);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    EXPECT(ui().layout().right.w == was + 50.0F);
}

// Springs: both lists, the ends as links, and no trails to switch.
Script springs()
{
    co_await settle();
    EXPECT(!find("Trails"));
    ui().select(Entity{EntityKind::Spring, 1});
    co_await settle();
    EXPECT(shows("Rest length"));
    EXPECT(shows("Current length"));
    click("Node 2");
    co_await settle();
    EXPECT(ui().selection()->kind == EntityKind::Body);
    EXPECT(shows("None (point mass)"));
}

// A failed step: what it says, and that what is shown is still the last state.
Script failing_step()
{
    co_await settle();
    ui().select(Entity{EntityKind::Body, 1});
    co_await settle();
    click("Play");
    for (int i = 0; i < 400 && !state_is("Failed"); ++i)
    {
        co_await settle();
    }
    EXPECT(state_is("Failed"));
    const std::string step = std::to_string(shown_step());
    EXPECT(shows("Error: step " + std::to_string(shown_step() + 1) +
                 " failed: Invalid state. The view shows step " + step +
                 ", the last one that succeeded. Reset starts again."));
    EXPECT(shows("at step " + step));
    EXPECT(ui().selection()->index == 1);
    click("Reset");
    co_await settle();
    EXPECT(state_is("Ready"));
}

// Values can be read and copied, and a file can be read again.
Script scenario_tab()
{
    fake.height = 2000.0F; // the whole tab fits
    co_await settle();
    click("Scenario");
    co_await settle();
    EXPECT(shows("Particles: 144"));
    EXPECT(shows("Report interval"));
    click("Copy run details");
    co_await settle();
    EXPECT(clipboard.find("hard_sphere_gas.scn") != std::string::npos);
    // A range is a minimum and a maximum beside each other.
    EXPECT(find("##Box min_x")->Min.y == find("##Box max_x")->Min.y);
    EXPECT(find("##Box min_y")->Min.y > find("##Box min_x")->Max.y);
    EXPECT(shows("min X"));
    EXPECT(shows("Not available before the first step"));
    click("Step");
    co_await settle();
    EXPECT(!shows("Not available before the first step"));
    click("Scenario");
    co_await settle();
    click("Reload file");
    co_await settle();
    EXPECT(shows("discard the current run at step 1?"));
    click("Load scenario");
    co_await frames(6);
    EXPECT(shown_step() == 0);
}

// Empties a field and types into it.
void fill_in(const std::string& id, const std::string& text)
{
    click(id);
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    key(ImGuiKey_Delete);
    type(text);
}

// Changing the settings: nothing happens to the run before they are applied,
// and then it starts again with them; what is refused, and the way back.
Script editing_settings()
{
    co_await settle();
    const std::string title = "Magnetic helix Charges magnetic_helix.scn";
    const std::string changed = "Magnetic helix Modified from file Charges magnetic_helix.scn";
    const std::string end = "Step 0 of 2000";
    fake.width = 1280.0F;
    fake.height = 1400.0F; // the whole form fits
    ui().select(Entity{EntityKind::Body, 0});
    key(ImGuiKey_RightBracket);
    click("Scenario");
    co_await settle();
    EXPECT(shows("As in the file"));
    EXPECT(shows("Coulomb constant M L^3 / (Q^2 T^2)"));
    EXPECT(!shows("Modified from file"));
    click("Step");
    click("Apply and restart"); // nothing to apply
    click("Revert to file");
    co_await settle();
    EXPECT(shows("Step 1 of 2000"));
    click("Reset");
    co_await settle();
    EXPECT(shows(end));
    EXPECT(!shows("Error"));

    // An edit: the run goes on as it was, and the form says what is not applied.
    click("Play");
    co_await frames(5);
    const float place = find("##Magnetic field (world) Z")->Min.y;
    fill_in("##Steps ", "50");
    co_await settle();
    EXPECT(find("##Magnetic field (world) Z")->Min.y == place); // typing moves nothing
    EXPECT(state_is("Running"));
    EXPECT(shows("1 change, not applied"));
    EXPECT(shows("In this run: 2000"));
    EXPECT(shows(" of 2000"));
    fill_in("##Magnetic field (world) Z", "0.5");
    co_await settle();
    EXPECT(shows("2 changes, not applied"));
    key(ImGuiKey_F6); // from the form to the 3D view
    key(ImGuiKey_F6);
    key(ImGuiKey_F6);
    key(ImGuiKey_F6);
    key(ImGuiMod_Ctrl | ImGuiKey_LeftArrow);
    co_await settle();
    const double turned = azimuth();
    click("Apply and restart");
    co_await frames(4);
    EXPECT(shows("Step 0 of 50"));
    EXPECT(state_is("Ready"));
    EXPECT(shows(changed));
    EXPECT(shows("Changed from the file"));
    EXPECT(shows("In the file: 2000"));
    EXPECT(!shows("In this run"));
    EXPECT(focused() == "Play");
    EXPECT((shown_speed() == "2x")); // all of the view is as it was
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 0}}));
    EXPECT(std::abs(azimuth() - turned) < 1e-3);
    click("Copy run details");
    co_await settle();
    EXPECT(clipboard.find("Steps: 50\n") != std::string::npos);
    EXPECT(clipboard.find("Modified from file: yes\nSteps: 50 (file: 2000)\n"
                          "Magnetic field (world): X 0, Y 0, Z 0.5 (file: ") !=
           std::string::npos);
    // A reset starts the applied run again, not the file's.
    key(ImGuiKey_Space);
    co_await frames(20);
    EXPECT(shown_step() == 50);
    click("Reset");
    co_await settle();
    EXPECT(shows("Step 0 of 50"));
    EXPECT(shows(changed));

    // Refused: the run is not touched, and the field at fault has the focus.
    click("Step");
    fill_in("##Softening length ", "-1");
    fill_in("##Fixed timestep ", "0x1");
    click("Apply and restart");
    co_await settle();
    EXPECT(shows("Error: not applied. A setting is not accepted."));
    EXPECT(shows("Error: Fixed timestep must be more than 0."));
    EXPECT(shows("Error: Softening length must be 0 or more, and below about 1.3e154."));
    EXPECT(focused() == "##Fixed timestep ");
    EXPECT(shows("Step 1 of 50"));
    const float at = find("##Fixed timestep ")->Min.y;
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("0.01");
    co_await settle();
    EXPECT(find("##Fixed timestep ")->Min.y == at); // correcting it does not move it
    EXPECT(!shows("Error: Fixed timestep"));
    EXPECT(shows("Error: Softening length"));
    fill_in("##Softening length ", "0");
    co_await settle();
    fill_in("##Report interval (steps) ", "1");
    fill_in("##Steps ", "100000000");
    click("Apply and restart");
    co_await settle();
    EXPECT(shows("Error: not applied. scenario would print more than 100000 reports (raise "
                 "output_every)."));
    EXPECT(shows("Step 1 of 50"));

    // Another scenario would lose the changes, also at step 0, and says so.
    click("Reload file");
    co_await settle();
    EXPECT(shows("Load Magnetic helix and discard the current run at step 1 and the changed "
                 "settings?"));
    click("Cancel");
    click("Reset");
    click("Reload file");
    co_await settle();
    EXPECT(shows("Load Magnetic helix and discard the changed settings?"));
    click("Cancel");
    co_await settle();

    // Also when the changes are applied and the form has nothing pending, and
    // from the picker.
    click("Revert to file");
    co_await settle();
    fill_in("##Steps ", "60");
    fill_in("##Electric field (world) X", "2");
    co_await settle();
    EXPECT(shows("17 M L^2 / T^2"));
    click("Apply and restart"); // at step 0, from step 0
    co_await frames(4);
    EXPECT(shows("Step 0 of 60"));
    EXPECT(shows("11 M L^2 / T^2")); // less 2 for each L along X: the values are new
    click("Scenarios");
    co_await settle();
    type("orbits");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Load Inclined orbits and discard the changed settings?"));
    key(ImGuiKey_Escape);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().picker_open());

    // Back to the file: the form first, and the run when it is applied.
    click("Revert to file");
    co_await settle();
    EXPECT(!shows("Error"));
    EXPECT(shows("In this run: 60"));
    EXPECT(shows(changed));
    click("Apply and restart");
    co_await frames(4);
    EXPECT(shows(end));
    EXPECT(!shows("Modified from file"));
    EXPECT(shows("As in the file"));
    // With nothing changed nothing is asked.
    click("Reload file");
    co_await frames(6);
    EXPECT(!shows("discard"));
    EXPECT(shows(end));

    // Edits that were never applied are not taken to another scenario.
    fill_in("##Steps ", "7");
    co_await settle();
    fake.dropped = {scenario_dir + "/inclined_orbits.scn"};
    co_await settle();
    EXPECT(shows("and discard the changed settings?"));
    click("Load scenario");
    co_await frames(6);
    EXPECT(shows("Inclined orbits Gravity inclined_orbits.scn"));
    EXPECT(shows("Step 0 of 12000"));
    EXPECT(shows("As in the file"));

    // Nor is the text of a field that was being edited.
    click("##Steps ");
    co_await settle();
    fake.dropped = {scenario_dir + "/magnetic_helix.scn"};
    co_await frames(6);
    EXPECT(shows(title));
    EXPECT(shows("{ 2000 }"));
    EXPECT(shows("As in the file"));
}

// In a narrow panel the note goes below its field, and a limit on the command
// line holds for the applied run as well.
Script narrow_settings()
{
    fake.height = 2400.0F;
    co_await settle();
    const viewer::Rect edge = ui().layout().right_splitter;
    mouse_to(edge.x + edge.w / 2, edge.y + edge.h / 2);
    mouse(ImGuiMouseButton_Left, true);
    mouse_to(edge.x + 300.0F, edge.y + edge.h / 2);
    mouse(ImGuiMouseButton_Left, false);
    co_await settle();
    click("Scenario");
    co_await settle();
    EXPECT(ui().layout().right.w == 240.0F);
    fill_in("##Gravity (world) X", "0.25");
    co_await settle();
    EXPECT(shows("In this run: 0, 0, 0"));
    EXPECT(find("##Gravity (world) X")->Max.x <= 1280.0F);
    // An edit that is out of sight is still named, and the numbers of an object
    // stand under each other where three do not fit on a line.
    EXPECT(!shows("Settings not applied"));
    ui().select(Entity{EntityKind::Body, 0});
    click("Inspector");
    co_await settle();
    EXPECT(shows("Settings not applied"));
    EXPECT(shows("X -3\nY -3\nZ "));
    for (const float width : std::array{800.0F, 640.0F, 480.0F, 1280.0F})
    {
        fake.width = width;
        co_await frames(4);
        EXPECT(shows("Settings not applied"));
    }
    click("Scenario");
    co_await settle();
    click("##Seed ");
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("18446744073709551615");
    co_await settle();
    click("Apply and restart");
    co_await frames(4);
    EXPECT(shows("Modified from file"));
    EXPECT(shows("Step 0 of 7"));
    click("##Seed ");
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("3");
    co_await settle();
    EXPECT(shows("18446...51615"));
}

// A gas with everything in the form changed by typing, and run to its end: the
// lines must be those of a file that says the same.
Script a_changed_run()
{
    fake.height = 1400.0F;
    co_await settle();
    click("Scenario");
    co_await settle();
    fill_in("##Steps ", "60");
    fill_in("##Report interval (steps) ", "20");
    fill_in("##Seed ", "18446744073709551615");
    fill_in("##Gravity (world) Z", "-1.5");
    fill_in("##Restitution ", "0.5");
    co_await settle();
    // The rest with the keyboard: the form scrolls to what the Tab key reaches.
    fake.height = 720.0F;
    for (int i = 0; i < 80 && focused() != "##Wall temperature (k_B = 1) min_x"; ++i)
    {
        key(ImGuiKey_Tab);
        co_await settle();
    }
    EXPECT(focused() == "##Wall temperature (k_B = 1) min_x");
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("2.5");
    for (int i = 0; i < 80 && focused() != "Apply and restart"; ++i)
    {
        key(ImGuiMod_Shift | ImGuiKey_Tab);
        co_await settle();
    }
    key(ImGuiKey_Space);
    co_await frames(4);
    EXPECT(shows("Modified from file"));
    EXPECT(shows("Seed: 18446744073709551615"));
    EXPECT(focused() == "Play");
    key(ImGuiKey_Space);
    while (!state_is("Finished"))
    {
        EXPECT(fake.program->frames < 5000);
        co_await settle();
    }
}

std::string report_lines(const std::string& printed)
{
    std::istringstream in{printed};
    std::string line;
    std::string out;
    while (std::getline(in, line))
    {
        if (line.rfind("step ", 0) == 0)
        {
            out += line + '\n';
        }
    }
    return out;
}
} // namespace

int main()
{
    bool good = true;
    good = run("from_picker_by_keyboard", from_picker_by_keyboard()) && good;
    good = run("run_bar_by_mouse", run_bar_by_mouse(), with_file("inclined_orbits.scn")) && good;
    viewer::Options short_run = with_file("inclined_orbits.scn", false);
    short_run.stop_at = 200;
    good = run("command_line_plays", command_line_plays(), short_run) && good;
    good = run("ending_under_the_focus", ending_under_the_focus(),
               [] {
                   viewer::Options options = with_file("inclined_orbits.scn");
                   options.stop_at = 200;
                   return options;
               }()) &&
           good;
    good = run("rows_by_keyboard", rows_by_keyboard(), with_file("hard_sphere_gas.scn")) && good;
    good = run("narrow_rows_by_keyboard", narrow_rows_by_keyboard(),
               with_file("box_stack.scn")) && good;
    good = run("reading_by_keyboard", reading_by_keyboard(), with_file("box_stack.scn")) && good;
    good = run("folding_an_empty_panel", folding_an_empty_panel()) && good;
    good = run("selection", selection(), with_file("box_stack.scn")) && good;
    good = run("finding_an_object", finding_an_object(), with_file("hard_sphere_gas.scn")) && good;
    good = run("following", following(), with_file("box_drop.scn")) && good;
    good = run("looking_from", looking_from(), with_file("box_stack.scn")) && good;
    good = run("replacing_a_run", replacing_a_run(), with_file("inclined_orbits.scn")) && good;
    good = run("opening_files", opening_files(), with_file("box_stack.scn")) && good;
    good = run("keyboard_everywhere", keyboard_everywhere(), with_file("inclined_orbits.scn")) &&
           good;
    good = run("camera_by_mouse", camera_by_mouse(), with_file("box_stack.scn")) && good;
    good = run("space_on_a_control", space_on_a_control(), with_file("inclined_orbits.scn")) &&
           good;
    good = run("arriving_files", arriving_files(), with_file("inclined_orbits.scn")) && good;
    good = run("reading_a_plot", reading_a_plot(), with_file("spring_tetrahedron.scn")) && good;
    good = run("copying_an_object", copying_an_object(), with_file("box_stack.scn")) && good;
    {
        // A second body whose axes are longer than a number can be, so that the
        // picture has to leave it out, and frames of half a second, which is
        // more than one frame may catch up.
        const fs::path far = fs::temp_directory_path() / "malloy_gui_far.scn";
        std::ofstream{far} << "type rigid3d\ndt 0.001\nsteps 100000\noutput_every 1000\n"
                              "rigid_body3d 1 1 1 1 0.5 0 0 0 0 0 0 0 0 0 0 0 0 0\n"
                              "rigid_body3d 1 1 1 1 1.7e308 5 0 0 0 0 0 0 0 0 0 0 0 0\n";
        viewer::Options slow;
        slow.path = far.string();
        slow.paused = true;
        slow.frame_time = 0.5;
        good = run("warnings", warnings(), slow) && good;
        fs::remove(far);
    }
    good = run("without_single_keys", without_single_keys(), with_file("inclined_orbits.scn")) &&
           good;
    good = run("look_of_the_world", look_of_the_world(), with_file("inclined_orbits.scn")) &&
           good;
    good = run("scaling", scaling(), with_file("box_stack.scn")) && good;
    good = run("small_windows", small_windows(), with_file("box_stack.scn")) && good;
    good = run("springs", springs(), with_file("spring_tetrahedron.scn")) && good;
    good = run("scenario_tab", scenario_tab(), with_file("hard_sphere_gas.scn")) && good;

    // Ctrl+Q ends the program in the middle of the script, which is the point.
    {
        viewer::Options missing;
        missing.path = "missing.scn";
        good = run("nothing_to_offer", nothing_to_offer(), missing, "no/such/folder", nullptr,
                   true) &&
               good;
    }

    // Two bodies that fall onto each other until their state overflows.
    const fs::path folder =
        fs::temp_directory_path() / ("malloy_gui_" + std::to_string(std::random_device{}()));
    fs::create_directories(folder);
    {
        std::ofstream{folder / "collapse.scn"}
            << "type nbody3d\ndt 0.01\nsteps 2000\ng 1e300\n"
               "body3 1e10 -1 0 0 0 0 0\nbody3 1e10 1 0 0 0 0 0\n";
        viewer::Options options;
        options.path = (folder / "collapse.scn").string();
        options.paused = true;
        good = run("failing_step", failing_step(), options) && good;
    }
    std::error_code ignored;
    fs::remove_all(folder, ignored);

    // Whatever was pressed, the reports are those of an untouched run.
    std::string untouched;
    {
        malloy::scenario::LoadResult loaded =
            malloy::scenario::load_scenario_file(scenario_dir + "/magnetic_helix.scn");
        const std::uint64_t steps = static_cast<std::uint64_t>(loaded.scenario.steps);
        std::ostringstream lines;
        viewer::Run<malloy::charges::Charge3DWorld> plain{
            std::move(loaded.scenario), malloy::scenario::make_charge3d_world,
            {std::nullopt, &lines, false}, 0.0};
        plain.report();
        for (std::uint64_t i = 0; i < steps; ++i)
        {
            plain.step();
        }
        untouched = lines.str();
    }
    std::string printed;
    good = run("busy_hands", busy_hands(), with_file("magnetic_helix.scn"), scenario_dir,
               &printed) &&
           good;
    if (report_lines(printed) != report_lines(untouched) || report_lines(untouched).empty())
    {
        std::cerr << "the interface changed the report lines:\n" << report_lines(printed);
        good = false;
    }

    good = run("editing_settings", editing_settings(), with_file("magnetic_helix.scn")) && good;
    viewer::Options short_gas = with_file("hard_sphere_gas.scn");
    short_gas.stop_at = 7;
    good = run("narrow_settings", narrow_settings(), short_gas) && good;
    {
        const fs::path gas = fs::temp_directory_path() / "malloy_gui_gas.scn";
        const std::string bodies = "type particles3d\nlattice3 3 3 3 1 0.1 1\n";
        std::ofstream{gas} << bodies;
        viewer::Options options;
        options.path = gas.string();
        options.paused = true;
        good = run("a_changed_run", a_changed_run(), options, scenario_dir, &printed) && good;
        fs::remove(gas);
        std::istringstream same{bodies +
                                "steps 60\noutput_every 20\nseed 18446744073709551615\n"
                                "gravity3 0 0 -1.5\nrestitution 0.5\nwall_temperature min_x "
                                "2.5\n"};
        std::ostringstream lines;
        viewer::Run<malloy::particles::ParticleWorld3D> plain{
            malloy::scenario::parse_scenario(same).scenario,
            malloy::scenario::make_particle3d_world,
            {std::nullopt, &lines, false},
            0.0};
        plain.report();
        while (plain.step())
        {
        }
        // What was printed from the moment the settings were applied.
        const std::size_t applied = printed.find("settings changed from the file:\nSteps: 60");
        const std::string after =
            applied == std::string::npos ? "" : report_lines(printed.substr(applied));
        if (after != report_lines(lines.str()) || after.empty())
        {
            std::cerr << "a run with changed settings is not the run of such a file:\n"
                      << printed << "expected\n"
                      << lines.str();
            good = false;
        }
    }

    if (fs::exists("imgui.ini") || fs::exists("imgui_log.txt"))
    {
        std::cerr << "the toolkit wrote a file into the working directory\n";
        good = false;
    }
    if (!good)
    {
        return 1;
    }
    std::cout << "malloy_viewer_gui_tests passed\n";
    return 0;
}
