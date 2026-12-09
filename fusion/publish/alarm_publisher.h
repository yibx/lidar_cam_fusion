#pragma once

// Publish layer: alarm sink. Logging plus optional handlers (PLC bridge, buzzer
// service, ...) subscribe here.

#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

#include "fusion/database/fusion_types.h"

namespace lcf::fusion {

class AlarmPublisher {
public:
    using Handler = std::function<void(const AlarmEvent &)>;

    void subscribe(Handler handler);
    void publish(const AlarmEvent &event);

    std::uint64_t total() const;

private:
    mutable std::mutex mutex_;
    std::vector<Handler> handlers_;
    std::uint64_t total_ = 0;
};

}  // namespace lcf::fusion
