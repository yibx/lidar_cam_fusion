#include "lidar/channel/lidar_channel.h"

namespace lcf::lidar {

LidarChannel::LidarChannel(std::size_t capacity) : queue_(capacity) {}

bool LidarChannel::push(const LidarFramePtr &frame) { return queue_.push(frame); }

bool LidarChannel::pop(LidarFramePtr *frame, int timeout_ms) { return queue_.pop(frame, timeout_ms); }

void LidarChannel::close() { queue_.close(); }

std::size_t LidarChannel::size() const { return queue_.size(); }

std::uint64_t LidarChannel::dropped() const { return queue_.dropped(); }

}  // namespace lcf::lidar
