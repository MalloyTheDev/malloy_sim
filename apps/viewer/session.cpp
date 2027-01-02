#include "session.hpp"

#include <algorithm>
#include <iostream>
#include <utility>

#include <malloy/nodes/rebuild.hpp>
#include <malloy/pipes/measures.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scenario/templates.hpp>
#include <malloy/script/for_nodes.hpp>
#include <malloy/view3d/water.hpp>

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

Session::Session(const Options& options, Loaded opened, Playback run)
    : options_{options},
      path_{std::move(opened.path)},
      description_{first_paragraph(opened.start.file.record.start.notes)},
      file_{std::move(opened.start.scenario)},
      checks_{std::move(opened.start.file.checks)},
      saved_tick_{opened.start.file.tick},
      run_{std::move(run)}
{
}

Ending Session::run_interactive(Program& program, bool play)
{
    if (play)
    {
        run_.play(program.clock());
    }
    if (saved_tick_ > 0)
    {
        // Where somebody left it, past the end as well, if nothing was said about a stop.
        run_.go_to(std::min(saved_tick_, options_.stop_at.value_or(saved_tick_)), program.clock());
    }
    drawn_ = program.detail(place_of(run_.worlds()));
    program.shelf.stock(run_);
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
        RunView view = run_view();
        view.to_add = &program.shelf.items();
        Actions actions = gui.update(&view, program.rate.tick(wall_seconds()));
        if (!program.carry_out(actions))
        {
            break;
        }
        if (actions.save_to)
        {
            save(*actions.save_to, gui);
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
            join_first_car(size, gui);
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
    const double speed = run_.speed(); // also when the size of its steps changes
    Playback::Begun begun = run_.again(scenario, options_.stop_at, now);
    if (!begun.run)
    {
        // The settings have been checked, so this is for a limit that only a scene has.
        std::cerr << path_ << ": " << begun.problem << '\n';
        return;
    }
    move_checks(scenario);
    run_ = std::move(*begun.run);
    run_.set_speed(speed, now);
    has_restarted(now);
}

// What the file checks is checked at the same moments when the steps have another size.
void Session::move_checks(const run_layer::Scenario& to)
{
    for (malloy::scene::Check& check : checks_)
    {
        check.tick = run_.same_moment(check.tick, to);
    }
}

void Session::has_restarted(double now)
{
    modified_ = !run_layer::changed_settings(run_.scenario(), file_).empty();
    script_group_ = 0;
    shown_ = Shown{}; // a new world at step 0 is not the old one there
    shown_.refresh(run_, no_id, now);
}

// What the top of the window calls it.
std::string Session::name() const
{
    if (!path_.empty())
    {
        return run_layer::title(run_layer::file_name(path_));
    }
    const std::string& given = run_.scene().start().name;
    return given.empty() ? new_scene : given;
}

// The run as a scene file, with where it stands (docs/14). What is in the window goes on.
void Session::save(const SaveTo& where, Interface& gui)
{
    if (where.kind == SaveKind::Numbers)
    {
        gui.take_saved(where, run_layer::save_text(
                                  where.path,
                                  run_layer::table_text(run_.history(), run_.scene().start().units,
                                                        [this](const std::string& channel) {
                                                            return malloy::scene::channel_name(
                                                                channel, run_.scene());
                                                        }),
                                  where.replace));
        return;
    }
    if (where.kind == SaveKind::Node)
    {
        gui.take_saved(where, run_layer::save_text(where.path, gui.node_text(), where.replace));
        return;
    }
    if (where.kind == SaveKind::Script)
    {
        gui.take_saved(where, run_layer::save_text(where.path, gui.desk().text, where.replace));
        return;
    }
    malloy::scene::SceneFile file = malloy::scene::to_file(run_.scene(), checks_);
    file.tick = run_.going_to().value_or(file.tick); // it may still be on its way there
    std::string& called = file.record.start.name;
    if (called.empty())
    {
        called = run_layer::title(run_layer::file_name(where.path));
        if (!malloy::scene::name_error(called).empty())
        {
            called.clear(); // the file's own name will do
        }
    }
    const std::string error = malloy::scene::save_scene(where.path, file, where.replace);
    if (error.empty())
    {
        path_ = where.path;
        file_ = run_.scenario();
        modified_ = false;
        saved_tick_ = file.tick;
        run_.mark_saved();
        set_window_title("MalloySim - " + name());
    }
    gui.take_saved(where, error);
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
    looks_.begin(frame_, run_.worlds().ids(EntityKind::Body), run_.scene().start().units);
    look_ = stage_.look_at(frame_, size);
}

// A road is long, so the view begins at its first car and goes along with it, from near the
// ground, where the road can be seen to go somewhere.
void Session::join_first_car(const ViewSize& size, Interface& gui)
{
    const std::vector<Id>& cars = run_.worlds().ids(EntityKind::Body);
    if (run_.worlds().cars() == nullptr || cars.empty())
    {
        return;
    }
    view3d::Frame first = viewer::build_frame(run_.worlds(), view3d::Bounds{});
    if (first.boxes.empty())
    {
        return;
    }
    first.boxes.resize(1);
    stage_.start(first, size, cars);
    stage_.orbit_by(0.0, -0.24);
    stage_.zoom(-2.5);
    stage_.toggle_follow();
    gui.select(cars.front());
}

// What the view follows when it does: the selected thing, if it moves. At a road it stays
// with a car that is no longer selected, since everything else drives out of sight.
std::optional<std::size_t> Session::followed(Id selection)
{
    const malloy::scene::Worlds& worlds = run_.worlds();
    const std::optional<run_layer::Entity> chosen = worlds.seat(selection);
    const bool moves = chosen && chosen->kind == EntityKind::Body;
    if (worlds.cars() == nullptr)
    {
        return moves ? std::optional<std::size_t>{chosen->index} : std::nullopt;
    }
    driven_ = moves ? selection : driven_;
    const std::optional<run_layer::Entity> seat = worlds.seat(driven_);
    return seat ? std::optional<std::size_t>{seat->index} : std::nullopt;
}

RunView Session::run_view() const
{
    RunView view;
    view.run = &run_;
    view.scenario = &run_.scenario();
    view.file = &file_;
    view.modified = modified_;
    view.path = path_;
    view.name = name();
    view.saved_tick = saved_tick_;
    view.description = description_;
    view.behind = behind_;
    view.dropped = frame_.dropped;
    view.has_points = has_points_;
    view.shown = &shown_;
    view.reach = stage_.bounds().radius;
    view.auto_fit = stage_.auto_fit();
    view.following = stage_.following();
    view.detail = drawn_;
    view.can_draw_full = can_draw_world(place_of(run_.worlds()));
    view.script_last = script_is_last();
    return view;
}

// Whether the last change is what a script added, and not still ahead. An edit of nodes is none
// of the changes, and Undo takes that back first.
bool Session::script_is_last() const
{
    const std::vector<malloy::scene::TimedChange>& changes = run_.scene().changes();
    return script_group_ > 0 && !changes.empty() && changes.back().group == script_group_ &&
           !run_.scene().undoes_edit() && run_.scene().done() == changes.size();
}

// What a script made, as one change. In place of what it added last: that is taken back, and
// the new things come at the same moment, or the run is as it was.
void Session::add_script(Actions::AddScript wanted, Interface& gui, double now)
{
    if (wanted.again && !script_is_last())
    {
        return; // another change of this frame has come in between
    }
    const bool goes_on = run_.plays_on();
    std::optional<Playback> before;
    if (wanted.again)
    {
        before = run_;
        run_.undo(now);
    }
    malloy::script::Added added;
    const std::vector<malloy::scene::Problem> problems =
        run_.change_by([&](malloy::scene::Timeline& run) {
            added = malloy::script::add_to(run, wanted.made);
            return added.ok() ? std::vector<malloy::scene::Problem>{}
                              : std::vector<malloy::scene::Problem>{{no_id, {}, {}, "refused"}};
        });
    if (problems.empty())
    {
        script_group_ = run_.scene().changes().back().group;
    }
    else if (before)
    {
        run_ = std::move(*before);
    }
    if (goes_on && (problems.empty() || !wanted.again))
    {
        run_.play(now);
    }
    gui.take_script(added.ids.size(), std::move(added.errors));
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
    if (actions.put)
    {
        put(*actions.put, gui, size);
    }
    if (actions.add_script)
    {
        add_script(std::move(*actions.add_script), gui, now);
    }
    if (actions.edit_nodes)
    {
        malloy::scene::Recipe recipe = std::move(actions.edit_nodes->recipe);
        const bool is_new = recipe.id == no_id;
        const malloy::scene::Id id = is_new ? run_.new_id() : recipe.id;
        recipe.id = id;
        gui.take_nodes(is_new ? id : no_id,
                       run_.edit_recipe(std::move(recipe), actions.edit_nodes->field));
        if (actions.end_field)
        {
            run_.end_field();
        }
    }
    if (actions.remove_nodes)
    {
        gui.take_nodes(no_id, run_.remove_recipe(*actions.remove_nodes));
    }
    if (actions.build_nodes)
    {
        malloy::nodes::BuiltInto built;
        run_.change_by([&](malloy::scene::Timeline& run) {
            built = malloy::nodes::build_into(run, *actions.build_nodes,
                                              {malloy::script::for_nodes(), {}});
            return built.ok() ? std::vector<malloy::scene::Problem>{}
                              : std::vector<malloy::scene::Problem>{{no_id, {}, {}, "refused"}};
        });
        gui.take_built(built);
    }
    if (actions.grip)
    {
        std::vector<malloy::scene::Change> changes = hands_.take(
            *actions.grip, gui.tool(), run_, gui.selection(), pick_view(look_, size));
        if (!changes.empty())
        {
            gui.take_answer(run_.change(std::move(changes), {}));
        }
    }
    if (actions.undo || actions.redo)
    {
        gui.take_back();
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
        std::vector<malloy::scene::Check> before = checks_;
        if (*actions.open_copy < run_.copies().size())
        {
            move_checks(*run_.copies()[*actions.open_copy].scenario);
        }
        if (run_.open_copy(*actions.open_copy, now))
        {
            has_restarted(now);
        }
        else
        {
            checks_ = std::move(before);
            gui.take_answer(
                {{no_id, {}, {}, "this run cannot be begun again with the nodes as they are now"}});
        }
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

// A thing from the shelf: where it was let go of, or near the middle of the view.
void Session::put(const Actions::Put& wanted, Interface& gui, const ViewSize& size)
{
    const malloy::scene::Worlds& worlds = run_.worlds();
    malloy::scene::Spot spot{stage_.middle(), false, gui.selection()};
    if (wanted.at)
    {
        // On what is under the pointer if that can carry something, and otherwise at the
        // height where most things go round or stand. In between springs and charges no
        // height is better than another, so there it is as far away as the middle.
        const view3d::PickView view = pick_view(look_, size);
        view3d::Vec3 through = spot.at;
        view3d::Vec3 up = malloy::scene::up_in(worlds);
        if (const auto* const space = worlds.nbody(); space != nullptr && !space->bodies().empty())
        {
            const std::optional<Id> center = malloy::scene::held_by(worlds, through);
            through = malloy::scene::motion_of(worlds, *center)->position;
        }
        if (worlds.pipes() != nullptr)
        {
            through.z = malloy::pipes::ground_height(worlds.pipes()->vessels());
        }
        if (worlds.springs() != nullptr || worlds.charges() != nullptr)
        {
            up = view3d::Vec3{};
        }
        std::optional<view3d::Vec3> place;
        if (worlds.rigid() != nullptr)
        {
            // On what can be seen there, and on a floor that is hidden.
            view3d::Frame all = viewer::build_frame(worlds, stage_.bounds());
            leave_out(gui.hidden(), all, false);
            place = view3d::place_on_thing(
                drawn_ == Detail::Simple ? all : without_unseen_planes(all, look_.camera.position),
                view, *wanted.at);
        }
        place = place ? place : view3d::place_on_level(view, *wanted.at, through, up);
        if (!place)
        {
            return;
        }
        spot.at = *place;
        spot.exact = true;
    }
    malloy::scene::Making made = run_.ready(wanted.id, spot);
    if (const std::optional<Surface> surface = surface_of(wanted.id))
    {
        looks_.give(made.first, *surface);
    }
    if (worlds.cars() != nullptr)
    {
        paints_[made.first] = paint_of(wanted.id); // as its picture has it
    }
    const std::vector<malloy::scene::Problem> problems =
        made.changes.empty() ? std::vector<malloy::scene::Problem>{}
                             : run_.change(std::move(made.changes), {});
    gui.take_put(made.first, problems);
}

// The picture of the current state with the interface over it.
void Session::finish_frame(Program& program, std::vector<std::uint8_t>* pixels)
{
    Interface& gui = program.gui;
    const ViewSize size = view_size(gui);
    stage_.set_true_size(gui.true_size());
    const Layout& layout = gui.layout();
    stage_.set_covered(layout.shelf.empty() ? 0.0
                                            : static_cast<double>((layout.view.y + layout.view.h -
                                                                   layout.shelf.y) /
                                                                  layout.view.h));
    drawn_ = program.detail(place_of(run_.worlds()));
    build_frame();
    if (drawn_ != Detail::Simple)
    {
        keep_axes_of(gui.selection());
    }
    const std::optional<std::size_t> along_with = followed(gui.selection());
    if (!hands_.holding()) // the view stands still under a hand
    {
        look_ = stage_.look_at(frame_, size, along_with);
        fit_to_road();
    }
    leave_out(gui.hidden(), frame_); // after the view was chosen, which would move otherwise
    program.gallery.draw_next([&program](Place place) { return program.still_detail(place); });
    if (const int side = gui.shelf_picture_side(); side > 0)
    {
        program.shelf.draw_next(side, program.still_detail(place_of(run_.worlds())));
    }
    read_water();
    Overlay overlay = overlay_of(gui, size);
    gui.draw_overlay(overlay, run_view());
    outline_ = std::move(overlay.outline);
    draw(gui.trails() ? run_.trails().of(run_.worlds().ids(EntityKind::Body)) : TrailList{}, size,
         program, pixels);
}

// At a road there are hills, and the eye does not go into one. The road is long, and a car
// that one comes close to is not cut off for that.
void Session::fit_to_road()
{
    const auto* const cars = run_.worlds().cars();
    if (cars == nullptr)
    {
        return;
    }
    view3d::Camera& camera = look_.camera;
    const double away = malloy::math::distance(camera.position, camera.target);
    camera.near_plane =
        std::min(camera.near_plane, std::max(0.02 * away, 1e-5 * camera.far_plane));
    if (drawn_ != Detail::Simple)
    {
        constexpr double least = 0.9; // m
        landscape_.round(*cars, look_.camera);
        view3d::Vec3& eye = look_.camera.position;
        eye.z = std::max(eye.z, landscape_.height(*cars, eye.x, eye.y) + least);
    }
}

// The line round an object. A car has it on the road, round the place that it takes up.
std::optional<view3d::Outline> Session::outline_of(const run_layer::Entity& seat,
                                                   const ViewSize& size) const
{
    const view3d::PickView view = pick_view(look_, size);
    std::optional<view3d::Outline> round =
        view3d::outline(frame_, view, pick_kind(seat.kind), seat.index);
    const bool car = run_.worlds().cars() != nullptr && seat.kind == EntityKind::Body;
    if (!car || !round)
    {
        return round;
    }
    const auto box = std::find_if(frame_.boxes.begin(), frame_.boxes.end(),
                                  [&](const view3d::Box& b) { return b.source == seat.index; });
    if (box == frame_.boxes.end())
    {
        return round;
    }
    // Along the side that the eye is on, a little outside of it, and round both corners.
    const std::array<view3d::Vec3, 8>& c = box->corners;
    const view3d::Vec3 ahead = malloy::math::normalize(c[1] - c[0]) * 0.3;
    const double side = look_.camera.position.y < box->center.y ? -1.0 : 1.0;
    const view3d::Vec3 out{0.0, side * 0.3, 0.0};
    const view3d::Vec3 back = (side < 0.0 ? c[0] : c[2]) - ahead + out;
    const view3d::Vec3 front = (side < 0.0 ? c[1] : c[3]) + ahead + out;
    const view3d::Vec3 in{0.0, -side * 0.55, 0.0};
    view3d::Outline line;
    line.closed = false;
    line.label = round->label;
    for (const view3d::Vec3& p : {back + in, back, front, front + in})
    {
        const view3d::Vec3 at = view3d::project(view.camera, view.aspect, p);
        if (!(at.z >= view.camera.near_plane))
        {
            return round;
        }
        line.points.push_back({at.x, at.y});
    }
    return line;
}

// The number of each tank and each pipe that says most about it, in words. It takes as much as a
// step to find them, so they are kept for as long as those of a panel.
void Session::read_water()
{
    const auto* const water = run_.worlds().pipes();
    if (water == nullptr || (water_read_ && water_version_ == run_.version() &&
                             (water_tick_ == run_.tick() ||
                              (run_.moving() && wall_seconds() - water_at_ < Shown::interval &&
                               wall_seconds() >= water_at_))))
    {
        return;
    }
    water_read_ = true;
    water_version_ = run_.version();
    water_tick_ = run_.tick();
    water_at_ = wall_seconds();
    water_words_.clear();
    std::vector<run_layer::Quantity> numbers = run_layer::main_numbers(*water);
    const std::vector<Id>& vessels = run_.worlds().ids(EntityKind::Body);
    const std::vector<Id>& pipes = run_.worlds().ids(EntityKind::Spring);
    for (std::size_t i = 0; i < numbers.size(); ++i)
    {
        const run_layer::Quantity number = run_layer::in_daily_units(std::move(numbers[i]));
        if (number.has_value())
        {
            water_words_[i < vessels.size() ? vessels[i] : pipes[i - vessels.size()]] =
                run_layer::format_number(number.components[0].value, 3) + ' ' +
                (number.unit.empty() ? "m deep" : number.unit);
        }
    }
}

Overlay Session::overlay_of(const Interface& gui, const ViewSize& size) const
{
    Overlay overlay;
    overlay.axes = view3d::view_axes(look_.camera);
    if (!gui.hidden().contains(gui.selection()))
    {
        overlay.tool = hands_.marks(gui.tool(), run_, gui.selection(), pick_view(look_, size));
    }
    if (const std::optional<run_layer::Entity> seat = run_.worlds().seat(gui.selection()))
    {
        overlay.outline = outline_of(*seat, size);
    }
    const std::vector<Id>& bodies = run_.worlds().ids(EntityKind::Body);
    const auto& far = shown_.too_far_out();
    const view3d::PickView view = pick_view(look_, size);
    if (run_.worlds().pipes() != nullptr)
    {
        const auto words = [this](Id id) {
            const auto found = water_words_.find(id);
            return found == water_words_.end() ? std::string{} : found->second;
        };
        // A name on a pipe would hide it, and goes a little over it.
        const double over = 24.0 / view.viewport_height_pixels;
        overlay.value = words(gui.selection());
        if (const auto seat = run_.worlds().seat(gui.selection());
            seat && seat->kind == EntityKind::Spring && overlay.outline)
        {
            overlay.outline->label.y += over;
        }
        for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring})
        {
            const std::vector<Id>& ids = run_.worlds().ids(kind);
            for (std::size_t i = 0; gui.names() && names_fit(run_.worlds()) && i < ids.size(); ++i)
            {
                if (const auto around = view3d::outline(frame_, view, pick_kind(kind), i))
                {
                    malloy::math::Vec2 at = around->label;
                    at.y += kind == EntityKind::Spring ? over : 0.0;
                    overlay.names.push_back({ids[i], at, false, words(ids[i])});
                }
            }
        }
        return overlay; // none of it has a place that moves, so none can be too far out
    }
    const auto name = [&](std::size_t body, bool too_far) {
        // Over the top of it, where its outline would have its name.
        if (const auto around = view3d::outline(frame_, view, view3d::PickKind::Body, body))
        {
            overlay.names.push_back({bodies[body], around->label, too_far});
        }
    };
    if (gui.names() && bodies.size() <= most_names)
    {
        for (const bool too_far : {true, false}) // a mark before a name that it would stand on
        {
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                if (far.contains(bodies[i]) == too_far)
                {
                    name(i, too_far);
                }
            }
        }
    }
    else if (!far.empty())
    {
        // There can be very many of them. Those that are seen have their marks, up to a number.
        for (const std::size_t body : view3d::bodies_in_view(frame_, view))
        {
            if (overlay.names.size() < most_names && far.contains(bodies[body]))
            {
                name(body, true);
            }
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
    has_points_ = !frame_.points.empty();
}

// What a person has hidden is not in the picture, and so it cannot be clicked there either.
void Session::leave_out(const std::set<Id>& hidden, view3d::Frame& frame, bool planes_too) const
{
    std::array<std::set<std::size_t>, 3> gone; // of each kind, by its place in the world
    bool any = false;
    for (const Id id : hidden)
    {
        const std::optional<run_layer::Entity> seat = run_.worlds().seat(id);
        if (seat && (planes_too || seat->kind != EntityKind::Plane))
        {
            gone[static_cast<std::size_t>(seat->kind)].insert(seat->index);
            any = true;
        }
    }
    if (!any)
    {
        return;
    }
    const auto left_out = [&gone](const auto& drawn) {
        using view3d::Role;
        constexpr std::array on_pipes{Role::Spring, Role::Pipe, Role::Pump, Role::Motor,
                                      Role::Valve,  Role::Flow, Role::Jet};
        const bool joins =
            std::find(on_pipes.begin(), on_pipes.end(), drawn.role) != on_pipes.end();
        const EntityKind kind = joins                                ? EntityKind::Spring
                                : drawn.role == view3d::Role::Ground ? EntityKind::Plane
                                                                     : EntityKind::Body;
        return (joins || view3d::is_subject(drawn.role) || drawn.role == view3d::Role::Ground ||
                drawn.role == view3d::Role::Stand) &&
               gone[static_cast<std::size_t>(kind)].contains(drawn.source);
    };
    std::erase_if(frame.spheres, left_out);
    std::erase_if(frame.boxes, left_out);
    std::erase_if(frame.tubes, left_out);
    std::erase_if(frame.patches, left_out);
    std::erase_if(frame.segments, left_out);
    std::erase_if(frame.points, left_out);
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

WorldPicture Session::full_picture(const TrailList& trails, const ViewSize& size)
{
    WorldChoices choices;
    choices.place = place_of(run_.worlds());
    if (const auto* const cars = hands_.shown(run_).cars())
    {
        choices.cars = cars;
        for (const Id id : hands_.shown(run_).ids(EntityKind::Body))
        {
            choices.turns.push_back(paints_.try_emplace(id, paints_.size()).first->second);
        }
        choices.land = &landscape_.round(*cars, look_.camera);
    }
    choices.bounds = stage_.bounds();
    choices.trails = trails;
    choices.scale = size.scale;
    choices.ids = run_.worlds().ids(EntityKind::Body);
    choices.surfaces = looks_.surfaces();
    choices.units = run_.scene().start().units;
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
        RunView view = run_view();
        view.to_add = &program.shelf.items();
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
    if (!can_draw_world(place_of(run_.worlds())))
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
    picture.bars.clear();
    picture.cars.clear();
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
