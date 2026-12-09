#pragma once

// Device layer: owns the RTSP session, its reconnect policy and the timestamp
// offset. No queueing and no inference happens here.

#include <cstdint>
#include <string>

#include <opencv2/videoio.hpp>

#include "camera/config/camera_config.h"
#include "camera/database/camera_frame.h"

namespace lcf::camera {

class CameraDevice {
public:
    explicit CameraDevice(const CameraConfig &config);
    ~CameraDevice();

    CameraDevice(const CameraDevice &) = delete;
    CameraDevice &operator=(const CameraDevice &) = delete;

    bool open(std::string *error);
    void close();

    // Fills one frame; returns false when the stream is down and a reconnect is
    // pending. Never blocks longer than the configured read timeout.
    bool grab(CameraFrame *frame);

    bool connected() const { return connected_; }
    std::uint64_t reconnect_count() const { return reconnect_count_; }

private:
    bool connect(std::string *error);
    void schedule_reconnect();

    CameraConfig config_;
    cv::VideoCapture capture_;
    bool connected_ = false;
    double next_reconnect_ts_ = 0.0;
    int reconnect_delay_ms_ = 0;
    std::uint64_t reconnect_count_ = 0;
    std::uint64_t seq_ = 0;
};

}  // namespace lcf::camera
