#include "fusion/publish/alarm_publisher.h"

#include <utility>

#include "common/infrastructure/log.h"

namespace lcf::fusion {

void AlarmPublisher::subscribe(Handler handler) {
    std::lock_guard<std::mutex> lock(mutex_);
    handlers_.push_back(std::move(handler));
}

void AlarmPublisher::publish(const AlarmEvent &event) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++total_;
    }

    LOG_WARN("ALARM id=" << event.id << " class=" << event.class_name << " distance="
                         << event.distance << " m, " << (event.is_static ? "static" : "moving")
                         << (event.proximity_warn ? ", proximity by image size" : ""));

    std::vector<Handler> handlers;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        handlers = handlers_;
    }
    for (const auto &handler : handlers) {
        if (handler) handler(event);
    }
}

std::uint64_t AlarmPublisher::total() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return total_;
}

}  // namespace lcf::fusion
