#include "common/infrastructure/metrics.h"

#include "common/infrastructure/time_util.h"

namespace lcf::common {

RateCounter::RateCounter(double window_sec) : window_sec_(window_sec < 0.1 ? 0.1 : window_sec) {
    window_start_ = now_sec();
}

void RateCounter::tick(std::uint64_t count) {
    std::lock_guard<std::mutex> lock(mutex_);
    window_count_ += count;
    total_ += count;
}

double RateCounter::rate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const double elapsed = now_sec() - window_start_;
    if (elapsed >= window_sec_) {
        last_rate_ = static_cast<double>(window_count_) / elapsed;
        window_count_ = 0;
        window_start_ = now_sec();
    }
    return last_rate_;
}

std::uint64_t RateCounter::total() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return total_;
}

}  // namespace lcf::common
