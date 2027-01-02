#include "session.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <utility>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scenario/templates.hpp>

#include "self_test.hpp"
#include "window.hpp"

namespace viewer
{
namespace run_layer = malloy::scenario;
namespace view3d = malloy::view3d;
using malloy::scene::Id;
using malloy::scene::no_id;
using run_layer::EntityKind;

namespace
{
constexpr float low_resolution = 0.6F; // of the full look, on a slow computer

view3d::PickKind pick_kind(EntityKind kind)
{
    switch (kind)
    {
    case EntityKind::Spring:
        return view3d::PickKind::Spring;
    case EntityKind::Plane:
        return view3d::PickKind::Plane;
    case EntityKind::Body:
        break;
    }
    return view3d::PickKind::Body;
}

EntityKind entity_kind(view3d::PickKind kind)
{
    switch (kind)
    {
    case view3d::PickKind::Spring:
        return EntityKind::Spring;
    case view3d::PickKind::Plane:
        return EntityKind::Plane;
    case view3d::PickKind::Body:
        break;
    }
    return EntityKind::Body;
}

ViewSize view_size(const Interface& gui)
{
    const Rect& r = gui.view();
    return ViewSize{std::max(static_cast<double>(r.w), 1.0),
                    std::max(static_cast<double>(r.h), 1.0), static_cast<double>(gui.scale())};
}
} // namespace

Session::Session(const Options& options, std::string path, run_layer::Scenario scenario,
                 Playback run)
    : options_{options},
      path_{std::move(path)},
      file_{std::move(scenario)},
      run_{std::move(run)}
{
}

Ending Session::run_interactive(Program& program, bool play)
{
    std::ifstream file{path_};
    description_ = run_layer::describe(file);
    if (play)
    {
        run_.play(program.clock());
    }
    drawn_ = program.detail();
    bool started = false;
    while (program.next_frame())
    {
        const double now = program.clock();
        Interface& gui = program.gui;
        shown_.refresh(run_, gui.selection(), now);
        if (hands_.holding())
        {
            shown_.hold(run_, hands_.shown(run_));
        }
        const RunView view = run_view();
        Actions actions = gui.update(&view, program.rate.tick(wall_seconds()));
        if (!program.carry_out(actions))
        {
            break;
        }
        if (std::optional<Loaded> next = gui.take_loaded())
        {
            finish_frame(program);
            return Ending{std::move(next), 0};
        }
        const ViewSize size = view_size(gui);
        if (!started)
        {
            // The first layout is known now, and with it the shape to fit.
            start_view(size);
            started = true;
        }
        apply(std::move(actions), gui, size, now);
        const bool free_to_take = !options_.frame_time;
        advance(now, free_to_take ? std::optional<double>{0.012} : std::nullopt);
        hands_.look_ahead(gui.tool(), run_, gui.selection(),
                          free_to_take ? std::optional<double>{0.006} : std::nullopt);
        finish_frame(program);
    }
    return Ending{std::nullopt, run_.state() == RunState::Failed ? 1 : 0};
}

// The same things with other settings, from step 0 and paused. It keeps the camera, the
// selection and the speed.
void Session::restart_with(const run_layer::Scenario& scenario, double now)
{
    const int speed = run_.speed_exponent();
    Playback::Begun begun = run_.again(scenario, options_.stop_at, now);
    if (!begun.run)
    {
        // The settings have been checked, so this is for a limit that only a scene has.
        std::cerr << path_ << ": " << begun.problem << '\n';
        return;
    }
    run_ = std::move(*begun.run);
    run_.set_speed_exponent(speed, now);
    has_restarted(now);
}

void Session::has_restarted(double now)
{
    modified_ = !run_layer::changed_settings(run_.scenario(), file_).empty();
    shown_ = Shown{}; // a new world at step 0 is not the old one there
    shown_.refresh(run_, no_id, now);
}

void Session::report_failure() const
{
    std::cerr << path_ << ": step " << (run_.tick() + 1) << " failed\n";
}

// Takes the steps due, and says so once when one fails.
void Session::advance(double now, std::optional<double> budget)
{
    if (hands_.holding())
    {
        run_.hold(now);
        behind_ = false;
        return;
    }
    const bool failed_before = run_.state() == RunState::Failed;
    run_.advance(now, budget);
    behind_ = run_.behind(now);
    if (run_.state() == RunState::Failed && !failed_before)
    {
        report_failure();
    }
}

void Session::start_view(const ViewSize& size)
{
    stage_.start(viewer::build_frame(run_.worlds(), view3d::Bounds{}), size,
                 run_.worlds().ids(EntityKind::Body));
    build_frame();
    looks_.begin(frame_, run_.worlds().ids(EntityKind::Body));
    look_ = stage_.look_at(frame_, size);
}

RunView Session::run_view() const
{
    RunView view;
    view.run = &run_;
    view.scenario = &run_.scenario();
    view.file = &file_;
    view.modified = modified_;
    view.path = path_;
    view.description = description_;
    view.behind = behind_;
    view.dropped = frame_.dropped;
    view.has_points = !frame_.points.empty();
    view.shown = &shown_;
    view.reach = stage_.bounds().radius;
    view.auto_fit = stage_.auto_fit();
    view.following = stage_.following();
    view.detail = drawn_;
    view.can_draw_full = can_draw_world();
    return view;
}

// What was asked for, in an order that lets one frame hold several: the object under
// the pointer first, in the picture that was clicked.
void Session::apply(Actions actions, Interface& gui, const ViewSize& size, double now)
{
    if (actions.click)
    {
        const bool full = drawn_ != Detail::Simple;
        const std::optional<view3d::Pick> hit =
            view3d::pick(full ? without_unseen_planes(frame_, look_.camera.position) : frame_,
                         pick_view(look_, size), actions.click->x, actions.click->y);
        gui.select(hit ? run_.worlds().at({entity_kind(hit->kind), hit->source}) : no_id);
    }
    if (actions.edit)
    {
        gui.take_answer(run_.change(std::move(actions.edit->group), actions.edit->field));
    }
    if (actions.end_field)
    {
        run_.end_field();
    }
    if (actions.grip)
    {
        if (std::optional<malloy::scene::Change> change =
                hands_.take(*actions.grip, gui.tool(), run_, gui.selection(),
                            pick_view(look_, size)))
        {
            gui.take_answer(run_.change({std::move(*change)}, {}));
        }
    }
    if (actions.undo)
    {
        run_.undo(now);
    }
    if (actions.redo)
    {
        run_.redo(now);
    }
    if (actions.open_copy)
    {
        run_.open_copy(*actions.open_copy, now);
        has_restarted(now);
    }
    if (actions.apply)
    {
        restart_with(*actions.apply, now);
    }
    if (actions.pause)
    {
        run_.pause(now);
    }
    if (actions.go_to)
    {
        run_.go_to(*actions.go_to, now);
    }
    if (actions.speed_exponent)
    {
        run_.set_speed_exponent(*actions.speed_exponent, now);
    }
    if (actions.play && !actions.pause)
    {
        run_.play(now);
    }
    if (actions.step && run_.can_step() && !run_.step(now))
    {
        report_failure();
    }
    if (actions.toggle_auto_fit)
    {
        stage_.toggle_auto_fit();
    }
    if (actions.toggle_follow)
    {
        stage_.toggle_follow();
    }
    if (actions.look_from)
    {
        stage_.look_from(*actions.look_from);
    }
    if (actions.refit)
    {
        stage_.refit(viewer::build_frame(run_.worlds(), stage_.bounds()), size,
                     run_.worlds().ids(EntityKind::Body));
    }
    if (actions.orbit_dx != 0.0 || actions.orbit_dy != 0.0)
    {
        stage_.orbit(actions.orbit_dx, actions.orbit_dy);
    }
    if (actions.orbit_yaw != 0.0 || actions.orbit_pitch != 0.0)
    {
        stage_.orbit_by(actions.orbit_yaw, actions.orbit_pitch);
    }
    if (actions.pan_dx != 0.0 || actions.pan_dy != 0.0)
    {
        stage_.pan(actions.pan_dx, actions.pan_dy, size);
    }
    if (actions.zoom != 0.0)
    {
        stage_.zoom(actions.zoom);
    }
}

// The picture of the current state with the interface over it.
void Session::finish_frame(Program& program, std::vector<std::uint8_t>* pixels)
{
    Interface& gui = program.gui;
    const ViewSize size = view_size(gui);
    stage_.set_true_size(gui.true_size());
    drawn_ = program.detail();
    build_frame();
    if (drawn_ != Detail::Simple)
    {
        keep_axes_of(gui.selection());
    }
    // Only what moves can be followed: a body, and not a spring or a plane.
    const std::optional<run_layer::Entity> seat = run_.worlds().seat(gui.selection());
    if (!hands_.holding()) // the view stands still under a hand
    {
        look_ = stage_.look_at(frame_, size,
                               seat && seat->kind == EntityKind::Body
                                   ? std::optional<std::size_t>{seat->index}
                                   : std::nullopt);
    }
    Overlay overlay = overlay_of(gui, size);
    gui.draw_overlay(overlay, run_view());
    outline_ = std::move(overlay.outline);
    draw(gui.trails() ? run_.trails().of(run_.worlds().ids(EntityKind::Body)) : TrailList{}, size,
         program, pixels);
}

Overlay Session::overlay_of(const Interface& gui, const ViewSize& size) const
{
    Overlay overlay;
    overlay.axes = view3d::view_axes(look_.camera);
    overlay.tool = hands_.marks(gui.tool(), run_, gui.selection(), pick_view(look_, size));
    if (const std::optional<run_layer::Entity> seat = run_.worlds().seat(gui.selection()))
    {
        overlay.outline = view3d::outline(frame_, pick_view(look_, size), pick_kind(seat->kind),
                                          seat->index);
    }
    const std::vector<Id>& bodies = run_.worlds().ids(EntityKind::Body);
    if (!gui.names() || bodies.size() > most_names)
    {
        return overlay;
    }
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        // Over the top of each, where its outline would have its name.
        const std::optional<view3d::Outline> around =
            view3d::outline(frame_, pick_view(look_, size), view3d::PickKind::Body, i);
        if (around)
        {
            overlay.names.push_back({bodies[i], around->label});
        }
    }
    return overlay;
}

// The frame of the current state, its points at the sizes they are shown with.
void Session::build_frame()
{
    frame_ = viewer::build_frame(hands_.shown(run_), stage_.bounds());
    if (sized_for_ != run_.version())
    {
        sized_for_ = run_.version();
        stage_.resize_points(frame_, run_.worlds().ids(EntityKind::Body));
        looks_.update(frame_, run_.worlds().ids(EntityKind::Body));
    }
    stage_.size_points(frame_);
}

// The full look shows how a body is turned by its surface, and draws the axes of the
// selected one only. What is not drawn is taken out of the frame, so that it cannot be
// clicked either.
void Session::keep_axes_of(Id chosen)
{
    using view3d::Role;
    const std::optional<run_layer::Entity> seat = run_.worlds().seat(chosen);
    std::erase_if(frame_.segments, [&](const view3d::Segment& s) {
        const bool axis = s.role == Role::AxisX || s.role == Role::AxisY || s.role == Role::AxisZ;
        return axis && !(seat && seat->kind == EntityKind::Body && seat->index == s.source);
    });
}

WorldPicture Session::full_picture(const TrailList& trails, const ViewSize& size) const
{
    WorldChoices choices;
    choices.place = run_.worlds().nbody() != nullptr ? Place::Space : Place::Workshop;
    choices.bounds = stage_.bounds();
    choices.trails = trails;
    choices.scale = size.scale;
    choices.ids = run_.worlds().ids(EntityKind::Body);
    choices.surfaces = looks_.surfaces();
    return world_picture(frame_, look_, choices);
}

// The frame, in the look there is time for.
void Session::draw(const TrailList& trails, const ViewSize& size, Program& program,
                   std::vector<std::uint8_t>* pixels)
{
    const Viewport viewport = to_viewport(program.gui.view());
    const CameraSetup camera = camera_setup(look_.camera);
    if (drawn_ == Detail::Simple)
    {
        painter_.paint(frame_, look_, trails, false, list_);
        present(Shot{camera, list_}, viewport, background_color, true, pixels);
        return;
    }
    list_.clear();
    const WorldPicture picture = full_picture(trails, size);
    program.pace.note(
        present(Shot{camera, list_, &picture, drawn_ == Detail::Full ? 1.0F : low_resolution},
                viewport, background_color, true, pixels));
}

// --- the self-test -------------------------------------------------------------------

// Its picture: only what can be computed from the render model, over the whole window.
void Session::draw_subjects(std::vector<std::uint8_t>* pixels)
{
    const ViewSize size{static_cast<double>(render_width()), static_cast<double>(render_height()),
                        1.0};
    build_frame();
    look_ = stage_.look_at(frame_, size);
    painter_.paint(frame_, look_, {}, true, list_);
    present(Shot{camera_setup(look_.camera), list_},
            Viewport{0, 0, render_width(), render_height()}, background_color, false, pixels);
}

// Draws the subjects, reads them back and checks them; reports and returns
// false on a failure.
bool Session::checked_frame(const char* when, std::vector<std::uint8_t>& pixels,
                                   PixelReport& total)
{
    draw_subjects(&pixels);
    const PixelReport r = check_pixels(pixels, render_width(), render_height(), background_color,
                                       frame_, look_);
    if (!r.ok())
    {
        std::cerr << "self-test: " << when << " (tick " << run_.tick() << "): " << r.failure
                  << '\n';
        return false;
    }
    total.drawn_pixels += r.drawn_pixels;
    total.subject_probes += r.subject_probes;
    total.clear_probes += r.clear_probes;
    return true;
}

// The interface over the world, with nothing selected and then with the first body: its
// parts are where the layout says, and the outline is on the object.
bool Session::checked_interface(Program& program)
{
    Interface& gui = program.gui;
    gui.choose_look(LookChoice::Simple); // whose background is one color
    std::vector<std::uint8_t> plain;
    std::vector<std::uint8_t> marked;
    const auto draw = [&](std::vector<std::uint8_t>* pixels) {
        ++program.frames;
        gui.prepare(1.0F);
        begin_interface();
        shown_.refresh(run_, gui.selection(), program.clock());
        const RunView view = run_view();
        gui.update(&view, 60.0);
        finish_frame(program, pixels);
    };
    for (int i = 0; i < 4; ++i)
    {
        draw(nullptr); // a card takes its height from the frame before
    }
    draw(&plain);
    gui.select(run_.worlds().at({EntityKind::Body, 0}));
    draw(nullptr);
    draw(&marked);
    std::string problem =
        check_panels(marked, render_width(), render_height(), gui.layout());
    if (problem.empty() && !outline_)
    {
        problem = "the selected object has no outline";
    }
    if (problem.empty())
    {
        problem = check_outline(plain, marked, render_width(), render_height(), gui.view(),
                                *outline_);
    }
    if (!problem.empty())
    {
        std::cerr << "self-test: interface: " << problem << '\n';
        return false;
    }
    return true;
}

// The full look: every subject is where the render model has it, which a picture
// without them shows.
bool Session::checked_look()
{
    if (!can_draw_world())
    {
        std::cerr << "self-test: the full look cannot be drawn\n";
        return false;
    }
    const ViewSize size{static_cast<double>(render_width()),
                        static_cast<double>(render_height()), 1.0};
    start_view(size);
    const Viewport whole{0, 0, render_width(), render_height()};
    const CameraSetup camera = camera_setup(look_.camera);
    keep_axes_of(malloy::scene::no_id);
    WorldPicture picture = full_picture({}, size);
    std::vector<std::uint8_t> with;
    std::vector<std::uint8_t> without;
    list_.clear();
    present(Shot{camera, list_, &picture}, whole, background_color, false, &with);
    picture.balls.clear();
    picture.blocks.clear();
    picture.star.reset();
    present(Shot{camera, list_, &picture}, whole, background_color, false, &without);
    const std::string problem =
        check_subjects(with, without, render_width(), render_height(), frame_, look_);
    if (!problem.empty())
    {
        std::cerr << "self-test: full look: " << problem << '\n';
        return false;
    }
    return true;
}

int Session::self_test(Program& program)
{
    const double frame_time = options_.frame_time.value_or(1.0 / 60.0); // the same on any machine
    PixelReport total;
    std::vector<std::uint8_t> first;
    std::vector<std::uint8_t> pixels;
    if (!options_.paused)
    {
        run_.play(0.0);
    }
    const ViewSize whole{static_cast<double>(render_width()),
                         static_cast<double>(render_height()), 1.0};
    start_view(whole);
    if (!checked_frame("first frame", first, total))
    {
        return 1;
    }
    std::uint64_t frames = 0;
    std::uint64_t checked = 1;
    while (run_.state() == RunState::Running && !(options_.frames && frames >= *options_.frames))
    {
        ++frames;
        advance(static_cast<double>(frames) * frame_time, std::nullopt);
        if (frames % 15 == 0)
        {
            if (!checked_frame("running", pixels, total))
            {
                return 1;
            }
            ++checked;
        }
        else
        {
            draw_subjects(nullptr);
        }
    }
    if (run_.state() == RunState::Failed)
    {
        return 1; // advance() has said why
    }
    if (!checked_frame("last frame", pixels, total))
    {
        return 1;
    }
    ++checked;
    const std::uint64_t last_tick = run_.tick();

    // Back to step 0: the very same picture as the first frame.
    run_.go_to(0, static_cast<double>(frames + 1) * frame_time);
    start_view(whole);
    if (!checked_frame("after going back", pixels, total))
    {
        return 1;
    }
    ++checked;
    if (pixels != first)
    {
        std::size_t differing = 0;
        for (std::size_t i = 0; i < std::min(pixels.size(), first.size()); ++i)
        {
            differing += pixels[i] != first[i] ? 1U : 0U;
        }
        std::cerr << "self-test: the picture after going back differs from the first one ("
                  << differing << " bytes)\n";
        return 1;
    }

    if (!checked_look() || !checked_interface(program))
    {
        return 1;
    }
    std::cout << "self-test passed: " << checked << " frames checked, " << frames
              << " frames run to tick " << last_tick << ", " << total.subject_probes
              << " subject probes, " << total.clear_probes << " clear probes, " << render_width()
              << "x" << render_height() << ", picture after going back identical, "
              << "full look, interface and selection outline drawn\n";
    return 0;
}
} // namespace viewer
