#pragma once

#include <cstdint>
#include <mutex>

namespace lcf::common {

// Counts events and reports a rate over a sliding window; also tracks drops so
// an overloaded stage is visible in the periodic status line.
class RateCounter {
public:
    explicit RateCounter(double window_sec = 1.0);

    void tick(std::uint64_t count = 1);

    double rate() const;
    std::uint64_t total() const;

private:
    mutable std::mutex mutex_;
    double window_sec_;
    mutable double window_start_ = 0.0;
    mutable std::uint64_t window_count_ = 0;
    std::uint64_t total_ = 0;
    mutable double last_rate_ = 0.0;
};

}  // namespace lcf::common
