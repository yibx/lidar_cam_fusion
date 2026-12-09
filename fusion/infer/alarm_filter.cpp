#include "fusion/infer/alarm_filter.h"

namespace lcf::fusion {

AlarmFilter::AlarmFilter(const FusionConfig &config) : config_(config) {}

bool AlarmFilter::evaluate(FusionObject *object, double now, AlarmEvent *event) {
    const bool close = object->proximity_warn || object->distance <= config_.alarm_distance;

    State &state = states_[object->id];
    state.last_seen = now;

    if (state.latched) {
        // Reset only beyond the wider distance so a target hovering at the
        // threshold cannot retrigger every frame.
        if (!close && object->distance > config_.alarm_reset_distance) state.latched = false;
        object->alarm = state.latched;
        return false;
    }

    if (!close) {
        object->alarm = false;
        return false;
    }

    state.latched = true;
    object->alarm = true;
    event->id = object->id;
    event->class_name = object->class_name;
    event->distance = object->distance;
    event->is_static = object->is_static;
    event->proximity_warn = object->proximity_warn;
    event->ts = now;
    return true;
}

void AlarmFilter::prune(double now) {
    for (auto it = states_.begin(); it != states_.end();) {
        if (now - it->second.last_seen > config_.alarm_stale_sec) {
            it = states_.erase(it);
        } else {
            ++it;
        }
    }
}

}  // namespace lcf::fusion
