#pragma once

// Fixed-capacity queue with an explicit drop policy: when the consumer falls
// behind, the oldest element is discarded so latency cannot grow unbounded.
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>

namespace lcf::common {

template <typename T>
class BoundedQueue {
public:
    explicit BoundedQueue(std::size_t capacity) : capacity_(capacity == 0 ? 1 : capacity) {}

    bool push(T item) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_) return false;
            while (buffer_.size() >= capacity_) {
                buffer_.pop_front();
                ++dropped_;
            }
            buffer_.push_back(std::move(item));
        }
        not_empty_.notify_one();
        return true;
    }

    bool pop(T *out, int timeout_ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!not_empty_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                 [this] { return closed_ || !buffer_.empty(); })) {
            return false;
        }
        if (buffer_.empty()) return false;  // closed and drained
        *out = std::move(buffer_.front());
        buffer_.pop_front();
        return true;
    }

    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        not_empty_.notify_all();
    }

    bool closed() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return closed_;
    }

    std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return buffer_.size();
    }

    std::uint64_t dropped() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable not_empty_;
    std::deque<T> buffer_;
    std::size_t capacity_;
    std::uint64_t dropped_ = 0;
    bool closed_ = false;
};

}  // namespace lcf::common
