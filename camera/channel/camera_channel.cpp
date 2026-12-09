#include "camera/channel/camera_channel.h"

namespace lcf::camera {

CameraChannel::CameraChannel(std::size_t capacity) : queue_(capacity) {}

bool CameraChannel::push(const CameraFramePtr &frame) { return queue_.push(frame); }

bool CameraChannel::pop(CameraFramePtr *frame, int timeout_ms) { return queue_.pop(frame, timeout_ms); }

void CameraChannel::close() { queue_.close(); }

std::size_t CameraChannel::size() const { return queue_.size(); }

std::uint64_t CameraChannel::dropped() const { return queue_.dropped(); }

}  // namespace lcf::camera
