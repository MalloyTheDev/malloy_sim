#pragma once

#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <malloy/scene/scene.hpp>
#include <malloy/script/script.hpp>

// The script that is being written in the Script tab (ADR 0025, docs/16): its text, the
// numbers it offers, and what came of running it. A script can take seconds, so it runs
// beside the window, on a copy of the scene, and the window goes on. No toolkit here.
namespace viewer
{
class ScriptDesk
{
public:
    using Scene = malloy::scene::Scene;

    ScriptDesk() = default;
    ~ScriptDesk() { stop(); } // or the window would stay until a slow script has ended
    ScriptDesk(const ScriptDesk&) = delete;
    ScriptDesk& operator=(const ScriptDesk&) = delete;

    // --- the text ---

    std::string text; // the interface's field writes here, and then says so
    void edited(double now);
    // Another script in its place, with the numbers that it begins with.
    void load(std::string script, std::string path);
    void mark_saved(std::string path);
    const std::string& path() const { return path_; } // empty while it is in no file
    bool unsaved() const { return text != saved_; }
    std::uint64_t loads() const { return loads_; } // how many scripts there have been

    // --- the numbers it offers ---

    const std::vector<malloy::script::Parameter>& parameters() const { return parameters_; }
    void choose(const std::string& name, double value);
    void put_back(); // those that the script has itself
    bool chosen() const { return !chosen_.empty(); }

    // --- running it ---

    // Once a frame: takes what has come back.
    void collect();
    // Whether it is to run. A text that is being typed waits until the hands rest.
    bool wants(double now) const { return due_ && !running_.valid() && now >= rest_until_; }
    void start(const Scene& scene, double now);
    // Runs it again although nothing was written, and without that wait.
    void again();
    void hurry() { rest_until_ = 0.0; } // not to wait for the hands
    // What the scene is like, in words of any kind: when they change, it runs again.
    void look_at(const std::string& scene);
    // For a text and numbers as they are now. Until then there is the last result, or none.
    bool current() const { return result_.has_value() && !due_ && !running_.valid(); }
    bool running() const { return running_.valid(); }
    // Since when there has been no answer to what is there, through all it was started for.
    double running_since() const { return started_; }
    const std::optional<malloy::script::Result>& result() const { return result_; }

private:
    void stop(); // nobody waits for the answer of this run

    std::string path_;
    std::string saved_;
    std::uint64_t loads_{0};
    std::vector<malloy::script::Parameter> parameters_;
    std::vector<malloy::script::Chosen> chosen_;
    std::optional<malloy::script::Result> result_;
    std::future<malloy::script::Result> running_;
    std::shared_ptr<std::atomic<bool>> stop_; // of that run
    std::string scene_;
    double started_{0.0};
    double rest_until_{0.0};
    bool due_{false};
    bool behind_{false}; // since started_
};

// A script to start from for a scene of this kind, for whoever has none.
std::string first_script(const malloy::scene::Scene& scene);

// Whether it runs for this scene, in a moment: for a list of scripts.
bool script_fits(const std::string& text, const malloy::scene::Scene& scene);

// The text of a script file, or why there is none.
struct ScriptFile
{
    std::string text;
    std::string error;
};
ScriptFile read_script(const std::string& path);
bool is_script_path(const std::string& path); // ".lua"

// The scripts in a folder, by their names.
std::vector<std::string> script_files(const std::string& folder);
} // namespace viewer
