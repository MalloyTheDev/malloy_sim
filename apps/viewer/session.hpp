#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scenario/templates.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/view3d.hpp>

#include "gui.hpp"
#include "picture.hpp"
#include "program.hpp"
#include "run.hpp"
#include "self_test.hpp"
#include "shown.hpp"
#include "stage.hpp"
#include "window.hpp"
#include "world_picture.hpp"

// One scenario from the moment it is loaded until another one, or the end of
// the program, takes its place. A session has one concrete world type; the
// switch that starts the next one stands outside (program.cpp), so nothing holds
// "one of five worlds" (ADR 0006, rule 12).
namespace viewer
{
template <typename World>
class Session
{
public:
    using Make = World (*)(const malloy::scenario::Scenario&);

    Session(const Options& options, std::string path, malloy::scenario::Scenario scenario,
            Make make, double now)
        : options_{options},
          path_{std::move(path)},
          file_{std::move(scenario)},
          make_{make},
          run_{start_run(file_, now)}
    {
    }

    // No window and no OpenGL: the same loop on a synthetic clock, printing the
    // report lines. Returns the exit code.
    int run_headless()
    {
        const double frame_time = options_.frame_time.value_or(1.0 / 60.0);
        run_.report();
        if (!options_.paused)
        {
            run_.play(0.0);
        }
        malloy::view3d::Bounds bounds = malloy::view3d::fit_bounds(
            malloy::view3d::build_frame(run_.world(), malloy::view3d::Bounds{}));
        std::uint64_t frames = 0;
        while (run_.state() == RunState::Running)
        {
            if (options_.frames && frames >= *options_.frames)
            {
                break;
            }
            ++frames;
            advance(static_cast<double>(frames) * frame_time, std::nullopt);
            // The same frame work as a windowed run, minus the drawing, so a
            // headless line also says that building frames changes nothing.
            const malloy::view3d::Frame frame = malloy::view3d::build_frame(run_.world(), bounds);
            bounds = malloy::view3d::merge(bounds, malloy::view3d::fit_bounds(frame));
        }
        return failed() ? 1 : 0;
    }

    // In the window, until the person quits or has loaded another scenario.
    // `play` starts it at once, as a path on the command line does.
    Ending run_interactive(Program& program, bool play)
    {
        std::ifstream file{path_};
        description_ = malloy::scenario::describe(file);
        run_.report();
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
            advance(now, options_.frame_time ? std::nullopt : std::optional<double>{0.012});
            finish_frame(program);
        }
        return Ending{std::nullopt, failed() ? 1 : 0};
    }

    int self_test(Program& program);

private:
    using EntityKind = malloy::scenario::EntityKind;
    using Entity = malloy::scenario::Entity;

    static malloy::view3d::PickKind pick_kind(EntityKind kind)
    {
        switch (kind)
        {
        case EntityKind::Spring:
            return malloy::view3d::PickKind::Spring;
        case EntityKind::Plane:
            return malloy::view3d::PickKind::Plane;
        case EntityKind::Body:
            break;
        }
        return malloy::view3d::PickKind::Body;
    }

    static EntityKind entity_kind(malloy::view3d::PickKind kind)
    {
        switch (kind)
        {
        case malloy::view3d::PickKind::Spring:
            return EntityKind::Spring;
        case malloy::view3d::PickKind::Plane:
            return EntityKind::Plane;
        case malloy::view3d::PickKind::Body:
            break;
        }
        return EntityKind::Body;
    }

    static ViewSize view_size(const Interface& gui)
    {
        const Rect& r = gui.view();
        return ViewSize{std::max(static_cast<double>(r.w), 1.0),
                        std::max(static_cast<double>(r.h), 1.0),
                        static_cast<double>(gui.scale())};
    }

    Run<World> start_run(malloy::scenario::Scenario scenario, double now) const
    {
        return Run<World>{std::move(scenario), make_,
                          typename Run<World>::Options{options_.stop_at, &std::cout,
                                                       !options_.headless && !options_.self_test},
                          now};
    }

    // The same bodies with other settings, from tick 0 and paused. Like a reset
    // it keeps the camera, the selection and the playback speed.
    void restart_with(malloy::scenario::Scenario scenario, double now)
    {
        const int speed = run_.speed_exponent();
        run_ = start_run(std::move(scenario), now);
        run_.set_speed_exponent(speed, now);
        shown_ = Shown<World>{}; // a new world at tick 0 is not the old one there
        shown_.refresh(run_, std::nullopt, now);
        const std::string changes = malloy::scenario::changed_settings(run_.scenario(), file_);
        modified_ = !changes.empty();
        std::cout << (modified_ ? "settings changed from the file:\n" + changes
                                : std::string{"settings of the file\n"});
        run_.report();
    }

    bool failed() const { return run_.state() == RunState::Failed; }

    void report_failure() const
    {
        std::cerr << path_ << ": step " << (run_.tick() + 1) << " failed\n";
    }

    // Runs the steps due, and says so once when one fails.
    void advance(double now, std::optional<double> budget)
    {
        const bool failed_before = failed();
        run_.advance(now, budget);
        behind_ = run_.behind(now);
        if (failed() && !failed_before)
        {
            report_failure();
        }
    }

    void start_view(const ViewSize& size)
    {
        stage_.start(malloy::view3d::build_frame(run_.world(), malloy::view3d::Bounds{}), size);
        build_frame();
        look_ = stage_.look_at(frame_, size);
    }

    RunView run_view() const
    {
        RunView view;
        view.scenario = &run_.scenario();
        view.file = &file_;
        view.modified = modified_;
        view.path = path_;
        view.description = description_;
        view.state = run_.state();
        view.tick = run_.tick();
        view.end_tick = run_.end_tick();
        view.time = run_.world().elapsed_time();
        view.speed_exponent = run_.speed_exponent();
        view.behind = behind_;
        view.failure = run_.failure();
        view.dropped = frame_.dropped;
        view.values_tick = shown_.tick();
        view.readouts = &shown_.readouts();
        view.changes = &shown_.changes();
        view.walls = shown_.walls().empty() ? nullptr : &shown_.walls();
        view.selected = &shown_.selected();
        view.history = &run_.history();
        view.leaves_trails = Run<World>::leaves_trails;
        view.auto_fit = stage_.auto_fit();
        view.following = stage_.following();
        view.detail = drawn_;
        view.can_draw_full = can_draw_world();
        return view;
    }

    // What was asked for, in an order that lets one frame hold several: the
    // object under the pointer first, in the picture that was clicked.
    void apply(Actions actions, Interface& gui, const ViewSize& size, double now)
    {
        if (actions.click)
        {
            const bool full = drawn_ != Detail::Simple;
            const std::optional<malloy::view3d::Pick> hit = malloy::view3d::pick(
                full ? without_unseen_planes(frame_, look_.camera.position) : frame_,
                pick_view(look_, size), actions.click->x, actions.click->y);
            gui.select(hit ? std::optional<Entity>{Entity{entity_kind(hit->kind),
                                                           hit->source}}
                            : std::nullopt);
        }
        if (actions.apply)
        {
            restart_with(std::move(*actions.apply), now);
        }
        if (actions.reset)
        {
            run_.reset(now); // paused, with the camera and the selection as they were
        }
        if (actions.speed_exponent)
        {
            run_.set_speed_exponent(*actions.speed_exponent, now);
        }
        if (actions.pause)
        {
            run_.pause(now);
        }
        else if (actions.play)
        {
            run_.play(now);
        }
        if (actions.step && run_.can_step() && !run_.step())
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
            stage_.refit(malloy::view3d::build_frame(run_.world(), stage_.bounds()), size);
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
    void finish_frame(Program& program, std::vector<std::uint8_t>* pixels = nullptr)
    {
        Interface& gui = program.gui;
        const ViewSize size = view_size(gui);
        stage_.set_true_size(gui.true_size());
        const std::optional<Entity>& chosen = gui.selection();
        drawn_ = program.detail();
        build_frame();
        if (drawn_ != Detail::Simple)
        {
            keep_axes_of(chosen);
        }
        // Only what moves can be followed: a body, and not a spring or a plane.
        look_ = stage_.look_at(frame_, size,
                               chosen && chosen->kind == EntityKind::Body
                                   ? std::optional<std::size_t>{chosen->index}
                                   : std::nullopt);
        Overlay overlay;
        overlay.axes = malloy::view3d::view_axes(look_.camera);
        if (chosen)
        {
            overlay.outline = malloy::view3d::outline(frame_, pick_view(look_, size),
                                                      pick_kind(chosen->kind), chosen->index);
        }
        const RunView view = run_view();
        gui.draw_overlay(overlay, &view);
        outline_ = std::move(overlay.outline);
        draw(gui.trails() ? &run_.trails() : nullptr, size, program, pixels);
    }

    // The frame of the current state, its points at the sizes they are shown with.
    void build_frame()
    {
        frame_ = malloy::view3d::build_frame(run_.world(), stage_.bounds());
        stage_.size_points(frame_);
    }

    // The full look shows how a body is turned by its surface, and draws the axes of
    // the selected one only. What is not drawn is taken out of the frame, so that it
    // cannot be clicked either.
    void keep_axes_of(const std::optional<Entity>& chosen)
    {
        using malloy::view3d::Role;
        std::erase_if(frame_.segments, [&](const malloy::view3d::Segment& s) {
            const bool axis =
                s.role == Role::AxisX || s.role == Role::AxisY || s.role == Role::AxisZ;
            return axis && !(chosen && chosen->kind == EntityKind::Body &&
                             chosen->index == s.source);
        });
    }

    WorldPicture full_picture(const Trails* trails, const ViewSize& size) const
    {
        WorldChoices choices;
        choices.place = std::is_same_v<World, malloy::nbody::NBody3DWorld> ? Place::Space
                                                                          : Place::Workshop;
        choices.bounds = stage_.bounds();
        choices.trails = trails;
        choices.scale = size.scale;
        return world_picture(frame_, look_, choices);
    }

    // The frame, in the look there is time for.
    void draw(const Trails* trails, const ViewSize& size, Program& program,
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
        program.pace.note(present(
            Shot{camera, list_, &picture, drawn_ == Detail::Full ? 1.0F : low_resolution},
            viewport, background_color, true, pixels));
    }

    // The self-test's picture: only what can be computed from the render model,
    // over the whole window.
    void draw_subjects(std::vector<std::uint8_t>* pixels)
    {
        const ViewSize size{static_cast<double>(render_width()),
                            static_cast<double>(render_height()), 1.0};
        build_frame();
        look_ = stage_.look_at(frame_, size);
        painter_.paint(frame_, look_, nullptr, true, list_);
        present(Shot{camera_setup(look_.camera), list_},
                Viewport{0, 0, render_width(), render_height()}, background_color, false, pixels);
    }

    bool checked_frame(const char* when, std::vector<std::uint8_t>& pixels, PixelReport& total);
    bool checked_interface(Program& program);
    bool checked_look();

    static constexpr float low_resolution = 0.6F; // of the full look, on a slow computer

    const Options& options_;
    std::string path_;
    std::string description_;
    malloy::scenario::Scenario file_; // as it was loaded
    Make make_;
    bool modified_{false}; // whether the run has other settings than the file
    Run<World> run_;
    bool behind_{false}; // whether the last frame ran late; the next one says so
    Shown<World> shown_;
    Stage stage_;
    Painter painter_;
    DrawList list_;
    malloy::view3d::Frame frame_; // the last picture, which a click is aimed at
    Look look_;
    std::optional<malloy::view3d::Outline> outline_;
    Detail drawn_{Detail::Simple}; // how the last picture was drawn
};

// Draws the subjects, reads them back and checks them; reports and returns
// false on a failure.
template <typename World>
bool Session<World>::checked_frame(const char* when, std::vector<std::uint8_t>& pixels,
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

// The interface around the scene, with nothing selected and then with body 0:
// the panels are where the layout says, and the outline is on the object.
template <typename World>
bool Session<World>::checked_interface(Program& program)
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
        draw(nullptr); // the bars take their height from the frame before
    }
    draw(&plain);
    gui.select(Entity{EntityKind::Body, 0});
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
template <typename World>
bool Session<World>::checked_look()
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
    keep_axes_of(std::nullopt);
    WorldPicture picture = full_picture(nullptr, size);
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

template <typename World>
int Session<World>::self_test(Program& program)
{
    const double frame_time = options_.frame_time.value_or(1.0 / 60.0); // the same on any machine
    PixelReport total;
    std::vector<std::uint8_t> first;
    std::vector<std::uint8_t> pixels;
    run_.report();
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
    if (failed())
    {
        return 1;
    }
    if (!checked_frame("last frame", pixels, total))
    {
        return 1;
    }
    ++checked;
    const std::uint64_t last_tick = run_.tick();

    // Restart: tick 0 again, and the very same picture as the first frame.
    run_.reset(static_cast<double>(frames + 1) * frame_time);
    start_view(whole);
    if (!checked_frame("after restart", pixels, total))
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
        std::cerr << "self-test: the picture after restart differs from the first one ("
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
              << "x" << render_height() << ", restart picture identical, "
              << "full look, panels and selection outline drawn\n";
    return 0;
}
} // namespace viewer
