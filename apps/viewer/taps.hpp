#pragma once

#include <map>
#include <vector>

// Keys that were pressed and let go of between two frames. Whoever only asks what is down at
// a frame never hears of them, and on a slow computer that is most of them.
namespace viewer
{
class Taps
{
public:
    struct Event
    {
        int key{0};
        bool down{false};
        int mods{0};
    };

    void note(const Event& event) { events_[event.key].push_back(event); }

    // What a look at the state of each key did not show since the last call, in order for
    // each. That look shows one change when a key is not as it was, and none when it is.
    std::vector<Event> take()
    {
        std::vector<Event> missed;
        for (const auto& [key, events] : events_)
        {
            missed.insert(missed.end(), events.begin() + static_cast<long>(events.size() % 2),
                          events.end());
        }
        events_.clear();
        return missed;
    }

private:
    std::map<int, std::vector<Event>> events_; // since the last call
};
} // namespace viewer
