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

std::uint64_t shown_tick()
{
    const std::size_t at = fake.text.rfind("Tick "); // the status bar is the last to say it
    return at == std::string::npos ? ~std::uint64_t{0}
                                   : std::stoull(fake.text.substr(at + 5));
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

void present(const CameraSetup& camera, const DrawList& scene, const Viewport& viewport, Rgb, bool,
             std::vector<std::uint8_t>*)
{
    ImGuiContext& g = *ImGui::GetCurrentContext();
    fake.text = g.LogBuffer.c_str();
    std::erase(fake.text, '\r'); // the toolkit ends a line in two characters on Windows
    g.LogBuffer.clear(); // so that finishing the log leaves the clipboard alone
    ImGui::LogFinish();
    ImGui::Render();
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
    fake.camera = camera;
    if (scene.triangles.size() >= 3)
    {
        std::copy_n(scene.triangles.begin(), 3, fake.drawn.begin());
    }
    fake.viewport = viewport;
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
    ImGui::DestroyContext();
    if (printed != nullptr)
    {
        *printed = out.str();
    }
    const bool good = !fake.failed && script.done() != quits;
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
    EXPECT(shows("Search"));
    EXPECT(ui().picker().chosen() == nullptr);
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
    EXPECT(shows("Type: rigid3d"));
    key(ImGuiKey_Enter);
    co_await frames(6);

    // Loaded: ready, at tick 0 and paused, with the focus on Play.
    EXPECT(!ui().picker_open());
    EXPECT(shows("gyroscope.scn (rigid3d)"));
    EXPECT(shows("Status: Ready"));
    EXPECT(shown_tick() == 0);
    EXPECT(focused() == "Play");
    EXPECT(fake.title == "MalloySim - gyroscope.scn");
    co_await frames(20);
    EXPECT(shown_tick() == 0);

    // Space plays and pauses, though the button it was on is now disabled.
    key(ImGuiKey_Space);
    co_await frames(10);
    EXPECT(shows("Status: Running"));
    EXPECT(shown_tick() > 0);
    EXPECT(focused() == "Pause");
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shows("Status: Paused"));
    const std::uint64_t at = shown_tick();
    co_await frames(10);
    EXPECT(shown_tick() == at);
    EXPECT(focused() == "Play");
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_tick() == at + 1);
    EXPECT(shows("Values at tick " + std::to_string(at + 1)));
    key(ImGuiKey_R);
    co_await settle();
    EXPECT(shows("Status: Ready"));
    EXPECT(shown_tick() == 0);
}

// Every button of the run bar with the mouse.
Script run_bar_by_mouse()
{
    co_await settle();
    EXPECT(!ui().picker_open());
    EXPECT(shows("Status: Ready"));
    EXPECT(shows("Tick 0 / 12000"));
    EXPECT(shows("Fixed timestep 0.001 T"));
    EXPECT(shows("Seed: not used"));
    EXPECT(shows("Units: normalized (default)"));
    click("Step");
    co_await settle();
    EXPECT(shown_tick() == 1);
    EXPECT(shows("Status: Paused"));
    click("Pause"); // disabled
    co_await settle();
    EXPECT(shown_tick() == 1);
    click("Play");
    co_await frames(30);
    EXPECT(shows("Status: Running"));
    EXPECT(shown_tick() > 300);
    click("Step"); // disabled while it runs
    click("Pause");
    co_await settle();
    EXPECT(shows("Status: Paused"));

    // Speed: powers of two to either end, where the button stops.
    for (int i = 0; i < 8; ++i)
    {
        click("-");
    }
    co_await settle();
    EXPECT(shows("Speed 1/64x min"));
    for (int i = 0; i < 7; ++i)
    {
        click("+");
    }
    co_await settle();
    EXPECT(shows("Speed 2x"));
    key(ImGuiKey_RightBracket);
    co_await settle();
    EXPECT(shows("Speed 4x"));
    key(ImGuiKey_LeftBracket);
    key(ImGuiKey_LeftBracket);
    co_await settle();
    EXPECT(shows("Speed 1x"));

    // Reset while it runs: paused at tick 0, and the speed is kept.
    key(ImGuiKey_RightBracket);
    click("Play");
    co_await frames(5);
    click("Reset");
    co_await frames(10);
    EXPECT(shows("Status: Ready"));
    EXPECT(shown_tick() == 0);
    EXPECT(shows("Speed 2x"));
}

// A file on the command line plays at once; the end of a run says so.
Script command_line_plays()
{
    co_await frames(5);
    EXPECT(shows("Status: Running"));
    EXPECT(shown_tick() > 0);
    co_await frames(30);
    EXPECT(shows("Status: Finished"));
    EXPECT(shows("The run has ended. Reset starts it again."));
    EXPECT(shown_tick() == 200);
    EXPECT(shows("Values at tick 200"));
    key(ImGuiKey_Space);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shown_tick() == 200);
    // Nothing is lost by loading another one now, so nothing is asked.
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    ui().request(scenario_dir + "/box_stack.scn");
    co_await frames(5);
    EXPECT(shows("box_stack.scn (rigid3d)"));
    EXPECT(shows("Status: Ready"));
}

// Selecting: with a click in the view, in the list, and with the arrows; what
// the inspector then says; and what clears it.
Script selection()
{
    co_await settle();
    EXPECT(shows("Select an object in the view or in the Objects list."));
    EXPECT(shows("Filter by index"));
    const viewer::Rect view = ui().view();
    // The middle box of the stack is in the middle of the fitted view.
    click_at(view.x + view.w * 0.5F, view.y + view.h * 0.5F);
    co_await settle();
    EXPECT(ui().selection().has_value());
    EXPECT(ui().selection()->kind == EntityKind::Body);
    EXPECT(shows("Position (world)"));
    EXPECT(shows("Collision shape"));
    const Entity first = *ui().selection();

    // It outlives steps and a reset, and the rows are of the current tick.
    key(ImGuiKey_N);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(ui().selection() == std::optional<Entity>{first});
    EXPECT(shows("Values at tick 2"));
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

    // The list: its heading is no object, the rows are, and the arrows move.
    const viewer::Rect left = ui().layout().left;
    const float list_top = left.y + 8 + 16 + 6 + 32 + 6; // label and field above it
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

    // By index, and Enter takes it.
    click_at(left.x + 60, left.y + 8 + 16 + 6 + 16);
    type("1");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().selection() == (std::optional<Entity>{Entity{EntityKind::Body, 1}}));
    type("7");
    co_await settle();
    click_at(left.x + 60, left.y + 8 + 16 + 6 + 16);
    key(ImGuiKey_End);
    type("7");
    co_await settle();
    EXPECT(shows("No object has index 17."));

    // The copied text is complete: a name, the tick and full precision.
    click("Copy values"); // the last one made, which is the readouts'
    co_await settle();
    EXPECT(clipboard.find("Tick 0\n") == 0);
    EXPECT(clipboard.find("Total energy") != std::string::npos);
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
            click("Play");
            break;
        case 1:
            click("Pause");
            break;
        case 2:
            click("Step");
            break;
        case 3:
            click_at(pick(view.x, view.x + view.w), pick(view.y + 50, view.y + view.h - 60));
            break;
        case 4:
            click(random() % 2 == 0 ? "Plots" : "Readouts");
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
    click("Play");
    co_await frames(3);
    while (!shows("Status: Finished"))
    {
        EXPECT(fake.program->frames < 60000);
        if (shows("Status: Paused") || shows("Status: Ready"))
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
    EXPECT(shows("Status: Running"));
    key(ImGuiMod_Ctrl | ImGuiKey_T);
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(shows("Status: Paused")); // opening it pauses
    const std::uint64_t at = shown_tick();
    click("Cancel");
    co_await frames(10);
    EXPECT(!ui().picker_open());
    EXPECT(shows("Status: Paused")); // and closing it does not play
    EXPECT(shown_tick() == at);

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
    EXPECT(shown_tick() == at);
    EXPECT(shows("inclined_orbits.scn (nbody3d)"));

    // A good one asks first, and the safe answer has the focus.
    const std::string question =
        "Load box_stack.scn and discard the current run at tick " + std::to_string(at) + "?";
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    EXPECT(shows(question));
    EXPECT(focused() == "Cancel");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!shows(question));
    EXPECT(shown_tick() == at);
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!shows(question));
    EXPECT(shows("inclined_orbits.scn (nbody3d)"));
    ui().select(Entity{EntityKind::Body, 2});
    ui().request(scenario_dir + "/box_stack.scn");
    co_await settle();
    click("Load scenario");
    co_await frames(6);
    EXPECT(shows("box_stack.scn (rigid3d)"));
    EXPECT(shows("Status: Ready"));
    EXPECT(shows("Speed 1x"));
    EXPECT(!ui().selection());
    EXPECT(focused() == "Play");

    // From the picker the question stands on top of it.
    click("Step");
    click("Scenarios");
    co_await settle();
    EXPECT(ui().picker_open());
    type("helix");
    co_await settle();
    key(ImGuiKey_Tab);
    key(ImGuiKey_Tab);
    key(ImGuiKey_DownArrow);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Load magnetic_helix.scn and discard the current run at tick 1?"));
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
    EXPECT(shows("magnetic_helix.scn (charges3d)"));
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
    click("Open file...");
    co_await frames(6);
    EXPECT(fake.dialogs == 2);
    EXPECT(shows("spring_tetrahedron.scn (springs3d)"));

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
    EXPECT(shown_tick() == 0);
    key(ImGuiKey_Escape); // from inside the field
    co_await settle();
    EXPECT(!ui().path_open());
    key(ImGuiMod_Ctrl | ImGuiKey_O);
    co_await settle();
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("\"" + scenario_dir + "/magnetic_helix.scn\" ");
    key(ImGuiKey_Enter);
    co_await frames(6);
    EXPECT(shows("magnetic_helix.scn (charges3d)"));

    fake.dropped = {scenario_dir + "/box_stack.scn", scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(shows("Drop one scenario file at a time."));
    EXPECT(shows("magnetic_helix.scn (charges3d)"));
    fake.dropped = {scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(shows("This is a 2D scenario (type nbody)."));
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await frames(6);
    EXPECT(shows("box_stack.scn (rigid3d)"));
    EXPECT(!ui().picker_open());
}

// A file on the command line that will not load opens the picker with why; and
// a folder without templates says so.
Script nothing_to_offer()
{
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(shows("Error: missing.scn could not be loaded"));
    EXPECT(shows("No scenario templates were found in "));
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
    const std::vector<std::string> order{"Scenarios", "Open file...", "View",      "Help",
                                         "Play",      "Step",         "Reset",     "-",
                                         "+",         "Refit",        "Auto-fit",  "Trails",
                                         "Inspector", "Scenario",     "Checks",    "Readouts",
                                         "Plots",     "Collapse"};
    // Play has the focus after a load, so the walk starts behind it.
    for (const std::string& label : order)
    {
        if (place(label) == last)
        {
            report() << "Tab never reaches " << label << '\n';
        }
        EXPECT(place(label) != last);
    }
    EXPECT(place("Refit") < place("Inspector"));
    EXPECT(place("Inspector") < place("Readouts"));
    EXPECT(shown_tick() == 0); // walking around presses nothing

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
    EXPECT(shown_tick() == 1);
    const double near = eye_distance();
    key(ImGuiKey_PageDown);
    co_await settle();
    EXPECT(eye_distance() > 1.1 * near);
    key(ImGuiKey_F);
    co_await settle();
    const viewer::CameraSetup before = fake.camera;
    key(ImGuiMod_Ctrl | ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shown_tick() == 1);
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
    EXPECT(shows("Status: Running"));
    key(ImGuiKey_Space);
    co_await settle();
    EXPECT(shows("Status: Paused"));
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Inspector");
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Readouts");
    key(ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Scenarios");
    key(ImGuiKey_Tab); // and back again, from one panel into another
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Scenarios");
    key(ImGuiMod_Shift | ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() != "Scenarios" && focused() != "Open file...");
    key(ImGuiKey_Tab);
    co_await settle();
    EXPECT(focused() == "Scenarios");
    key(ImGuiMod_Shift | ImGuiKey_F6);
    co_await settle();
    EXPECT(focused() == "Readouts");
    // Arrows move between tabs.
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(focused() == "Plots");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Latest: "));
    // Folding the panel away and back keeps the focus on the control.
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(focused() == "Collapse");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(!ui().layout().bottom_open);
    EXPECT(focused() == "Expand");
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(ui().layout().bottom_open);
    EXPECT(focused() == "Collapse");
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(focused() == "Plots");
    EXPECT(ui().trails());
    key(ImGuiKey_T);
    co_await settle();
    EXPECT(!ui().trails());
    key(ImGuiKey_T);

    // Help opens over it all and gives the focus back.
    key(ImGuiKey_F1);
    co_await settle();
    EXPECT(ui().help_open());
    EXPECT(shows("Double and halve the playback speed"));
    const std::uint64_t at = shown_tick();
    key(ImGuiKey_N); // not while a dialog is open
    co_await settle();
    EXPECT(shown_tick() == at);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().help_open());
    EXPECT(focused() == "Plots");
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
    click("Refit");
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
    EXPECT(shows("Status: Ready"));
    EXPECT(shown_tick() == 0);
    // Keys that are text in a field are nothing else.
    const viewer::Rect left = ui().layout().left;
    click_at(left.x + 60, left.y + 8 + 16 + 6 + 16);
    for (const ImGuiKey k : {ImGuiKey_N, ImGuiKey_T, ImGuiKey_RightBracket})
    {
        key(k);
    }
    type("2");
    co_await settle();
    EXPECT(shown_tick() == 0);
    EXPECT(!ui().trails());
    EXPECT(shows("Speed 1x"));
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
    EXPECT(shows("discard the current run at tick 1?"));
    click("Load scenario");
    co_await frames(6);
    EXPECT(shows("box_stack.scn (rigid3d)"));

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
    EXPECT(shows("inclined_orbits.scn (nbody3d)"));

    // While it plays: the question names a tick that stands still.
    click("Play");
    co_await frames(10);
    fake.dropped = {scenario_dir + "/box_stack.scn"};
    co_await settle();
    EXPECT(shows("Status: Paused"));
    const std::string question =
        "discard the current run at tick " + std::to_string(shown_tick()) + "?";
    co_await frames(5);
    EXPECT(shows(question));
    click("Cancel");
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(shows("Status: Running"));
    // Several at once are refused, and that pauses it too.
    fake.dropped = {scenario_dir + "/box_stack.scn", scenario_dir + "/box_drop.scn"};
    co_await settle();
    EXPECT(shows("Drop one scenario file at a time."));
    EXPECT(shows("Status: Paused"));
    key(ImGuiKey_Escape);
    co_await settle();
    click("Play");
    co_await frames(10);
    EXPECT(shows("Status: Running"));
    // And one that cannot be loaded opens the picker over a paused run.
    fake.dropped = {scenario_dir + "/two_body.scn"};
    co_await settle();
    EXPECT(ui().picker_open());
    EXPECT(shows("Status: Paused"));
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
    click("Plots");
    co_await settle();
    EXPECT(shows("{ Total energy }"));
    EXPECT(shows("at tick 4"));
    const ImRect first = *find("plot"); // the choice of the quantity is right above it
    click_at(first.Min.x + 150.0F, first.Min.y - 20.0F);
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
    EXPECT(shows("Tick 4, time 0.04: "));
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shows("Tick 3, time 0.03: "));
    EXPECT(shown_tick() == 4);
    key(ImGuiKey_Home);
    key(ImGuiKey_LeftArrow); // the first
    co_await settle();
    EXPECT(shows("Tick 0, time 0: "));
    key(ImGuiKey_RightArrow);
    co_await settle();
    EXPECT(shows("Tick 1, time 0.01: "));
    key(ImGuiKey_End);
    co_await settle();
    EXPECT(shows("Tick 4, time 0.04: "));

    // The words are inside the window, at the last sample too.
    EXPECT(tooltip_inside());
    fake.width = 500.0F;
    co_await settle();
    EXPECT(shows("Tick 4, time 0.04: "));
    EXPECT(tooltip_inside());
    fake.width = 1280.0F;
    co_await settle();

    // With the mouse: what is under the pointer, also after a click. The arrow
    // keys then work at once, from where they were: the latest.
    const ImRect plot = *find("plot");
    click_at(plot.GetCenter().x, plot.GetCenter().y);
    co_await settle();
    EXPECT(shows("Tick 2, time 0.02: "));
    mouse_to(plot.Min.x + 90.0F, plot.GetCenter().y);
    co_await settle();
    EXPECT(shows("Tick 0, time 0: "));
    key(ImGuiKey_LeftArrow);
    co_await settle();
    EXPECT(shows("Tick 3, time 0.03: "));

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
    EXPECT(shows("Tick 9, time "));
    key(ImGuiKey_N); // and stays on the latest, until an arrow key leaves it
    co_await settle();
    EXPECT(shows("Tick 10, time "));
    key(ImGuiKey_LeftArrow);
    key(ImGuiKey_N);
    co_await settle();
    EXPECT(shows("Tick 9, time "));
    // The setting for single keys stands in the help as well.
    key(ImGuiKey_F1);
    co_await settle();
    click("Single-key shortcuts (Space, N, R, ], [, F, A, T)");
    co_await settle();
    EXPECT(!ui().single_keys());
}

// What the inspector copies: the object, the tick and its values.
Script copying_an_object()
{
    co_await settle();
    key(ImGuiKey_N);
    ui().select(Entity{EntityKind::Body, 1});
    co_await settle();
    click("Collapse"); // leaves the inspector's button as the only one
    co_await settle();
    click("Copy values");
    co_await settle();
    EXPECT(clipboard.find("Body 1, tick 1\n") == 0);
    EXPECT(clipboard.find("Position (world)") != std::string::npos);
    EXPECT(clipboard.find("Total energy") == std::string::npos);
}

// A display that cannot keep up, and a picture that cannot hold everything.
Script warnings()
{
    co_await settle();
    EXPECT(shows("Warning: "));
    EXPECT(shows(" drawing items left out, because their values are not finite"));
    EXPECT(!shows("Behind"));
    click("Play");
    co_await frames(3);
    EXPECT(shows("Behind: playback is slower than requested"));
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
    EXPECT(shown_tick() == 0);
    EXPECT(shows("Status: Ready"));
    EXPECT(shows("Speed 1x"));
    EXPECT(ui().trails());
    key(ImGuiMod_Ctrl | ImGuiKey_Equal);
    co_await settle();
    EXPECT(ui().ui_percent() == 125);
    click("Trails");
    co_await settle();
    EXPECT(!ui().trails());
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
        if (item.label == "Play" || item.label == "Auto-fit" || item.label == "Plots" ||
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
    EXPECT(!shows("Values at tick"));
    click("Objects");
    co_await settle();
    EXPECT(shows("Filter by index"));
    // No room at all to open the panel in: no control that would do nothing.
    fake.height = 200.0F;
    co_await settle();
    EXPECT(!find("Expand"));
    fake.height = 560.0F;
    co_await settle();
    click("Expand");
    co_await settle();
    EXPECT(ui().layout().bottom_open);
    EXPECT(shows("Values at tick 0"));
    // The run bar wraps, so every control of it is inside the window.
    const std::array widths{1280.0F, 800.0F, 640.0F, 480.0F, 360.0F};
    for (const float width : widths)
    {
        fake.width = width;
        co_await frames(4);
        for (const char* label : {"Scenarios", "Open file...", "View", "Help", "Play", "Pause",
                                  "Step", "Reset", "-", "+"})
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
    EXPECT(shows("Status: Ready"));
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
    for (int i = 0; i < 400 && !shows("Status: Failed"); ++i)
    {
        co_await settle();
    }
    EXPECT(shows("Status: Failed"));
    const std::string tick = std::to_string(shown_tick());
    EXPECT(shows("Step " + std::to_string(shown_tick() + 1) + " failed: Invalid state. "
                 "Showing the last successful state at tick " + tick + "."));
    EXPECT(shows("Values at tick " + tick));
    EXPECT(ui().selection()->index == 1);
    click("Reset");
    co_await settle();
    EXPECT(shows("Status: Ready"));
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
    click("Checks");
    co_await settle();
    EXPECT(shows("Scenario checks are not evaluated by the viewer. Template checks run in the "
                 "scenario tests."));
    EXPECT(shows("Not available before the first step"));
    EXPECT(shows("min_x"));
    click("Step");
    co_await settle();
    EXPECT(!shows("Not available before the first step"));
    click("Scenario");
    co_await settle();
    click("Reload file");
    co_await settle();
    EXPECT(shows("discard the current run at tick 1?"));
    click("Load scenario");
    co_await frames(6);
    EXPECT(shown_tick() == 0);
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
    const std::string title = "magnetic_helix.scn (charges3d)";
    const std::string end = "Tick 0 / 2000";
    fake.width = 1280.0F;
    fake.height = 1400.0F; // the whole form fits
    ui().select(Entity{EntityKind::Body, 0});
    key(ImGuiKey_RightBracket);
    click("Scenario");
    co_await settle();
    EXPECT(shows("These are the values of the file."));
    EXPECT(shows("Coulomb constant, M L^3 / (Q^2 T^2)"));
    EXPECT(!shows("Modified from file"));
    click("Step");
    click("Apply and restart"); // nothing to apply
    click("Revert to file");
    co_await settle();
    EXPECT(shows("Tick 1 / 2000"));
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
    EXPECT(shows("Status: Running"));
    EXPECT(shows("Not applied yet."));
    EXPECT(shows("In this run:\n2000"));
    EXPECT(shows(" / 2000"));
    fill_in("##Magnetic field (world) Z", "0.5");
    co_await settle();
    key(ImGuiKey_F6); // from the form to the 3D view
    key(ImGuiKey_F6);
    key(ImGuiKey_F6);
    key(ImGuiKey_F6);
    key(ImGuiMod_Ctrl | ImGuiKey_LeftArrow);
    co_await settle();
    const double turned = azimuth();
    click("Apply and restart");
    co_await frames(4);
    EXPECT(shows("Tick 0 / 50"));
    EXPECT(shows("Status: Ready"));
    EXPECT(shows(title + " - Modified from file"));
    EXPECT(shows("|  Modified from file"));
    EXPECT(shows("This run has other values than the file."));
    EXPECT(shows("In the file:\n2000"));
    EXPECT(!shows("In this run"));
    EXPECT(focused() == "Play");
    EXPECT(shows("Speed 2x")); // all of the view is as it was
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
    EXPECT(shown_tick() == 50);
    click("Reset");
    co_await settle();
    EXPECT(shows("Tick 0 / 50"));
    EXPECT(shows(title + " - Modified from file"));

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
    EXPECT(shows("Tick 1 / 50"));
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
    EXPECT(shows("Tick 1 / 50"));

    // Another scenario would lose the changes, also at tick 0, and says so.
    click("Reload file");
    co_await settle();
    EXPECT(shows("Load magnetic_helix.scn and discard the current run at tick 1 and the changed "
                 "settings?"));
    click("Cancel");
    click("Reset");
    click("Reload file");
    co_await settle();
    EXPECT(shows("Load magnetic_helix.scn and discard the changed settings?"));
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
    click("Apply and restart"); // at tick 0, from tick 0
    co_await frames(4);
    EXPECT(shows("Tick 0 / 60"));
    EXPECT(shows("11 M L^2 / T^2")); // less 2 for each L along X: the values are new
    click("Scenarios");
    co_await settle();
    type("orbits");
    co_await settle();
    key(ImGuiKey_Tab);
    key(ImGuiKey_Tab);
    key(ImGuiKey_DownArrow);
    key(ImGuiKey_Enter);
    co_await settle();
    EXPECT(shows("Load inclined_orbits.scn and discard the changed settings?"));
    key(ImGuiKey_Escape);
    key(ImGuiKey_Escape);
    co_await settle();
    EXPECT(!ui().picker_open());

    // Back to the file: the form first, and the run when it is applied.
    click("Revert to file");
    co_await settle();
    EXPECT(!shows("Error"));
    EXPECT(shows("In this run:\n60"));
    EXPECT(shows(title + " - Modified from file"));
    click("Apply and restart");
    co_await frames(4);
    EXPECT(shows(end));
    EXPECT(!shows("Modified from file"));
    EXPECT(shows("These are the values of the file."));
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
    EXPECT(shows("inclined_orbits.scn (nbody3d)"));
    EXPECT(shows("Tick 0 / 12000"));
    EXPECT(shows("These are the values of the file."));

    // Nor is the text of a field that was being edited.
    click("##Steps ");
    co_await settle();
    fake.dropped = {scenario_dir + "/magnetic_helix.scn"};
    co_await frames(6);
    EXPECT(shows(title));
    EXPECT(shows("{ 2000 }"));
    EXPECT(shows("These are the values of the file."));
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
    EXPECT(shows("In this run: 0\n"));
    EXPECT(find("##Gravity (world) X")->Max.x <= 1280.0F);
    click("##Seed ");
    key(ImGuiMod_Ctrl | ImGuiKey_A);
    type("18446744073709551615");
    co_await settle();
    click("Apply and restart");
    co_await frames(4);
    EXPECT(shows("Modified from file"));
    EXPECT(shows("Tick 0 / 7"));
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
    while (!shows("Status: Finished"))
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
    good = run("selection", selection(), with_file("box_stack.scn")) && good;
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
