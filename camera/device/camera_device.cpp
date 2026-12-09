#include "camera/device/camera_device.h"

#include <algorithm>
#include <cstdlib>
#include <utility>
#include <vector>

#include <opencv2/core/version.hpp>

// Stream timeouts were introduced in OpenCV 4.5. Older builds (Ubuntu 20.04
// ships 4.2) keep working, only without an explicit open/read deadline.
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5)
#define LCF_HAS_STREAM_TIMEOUT 1
#else
#define LCF_HAS_STREAM_TIMEOUT 0
#endif

#include "common/infrastructure/log.h"
#include "common/infrastructure/time_util.h"

namespace {

// Credentials must never reach the log file.
std::string mask_credentials(const std::string &url) {
    const std::size_t scheme = url.find("://");
    if (scheme == std::string::npos) return url;
    const std::size_t at = url.find('@', scheme + 3);
    if (at == std::string::npos) return url;
    const std::size_t colon = url.find(':', scheme + 3);
    if (colon == std::string::npos || colon > at) return url;
    return url.substr(0, scheme + 3) + "***:***" + url.substr(at);
}

}  // namespace

namespace lcf::camera {

using common::now_sec;

CameraDevice::CameraDevice(const CameraConfig &config)
    : config_(config), reconnect_delay_ms_(config.reconnect_delay_ms) {}

CameraDevice::~CameraDevice() { close(); }

bool CameraDevice::open(std::string *error) {
    // FFmpeg reads this before opening the URL, so it must be set first.
    const std::string options = "rtsp_transport;" + config_.rtsp_transport;
    ::setenv("OPENCV_FFMPEG_CAPTURE_OPTIONS", options.c_str(), 1);

    if (!connect(error)) {
        schedule_reconnect();
        return false;
    }
    return true;
}

bool CameraDevice::connect(std::string *error) {
    if (capture_.isOpened()) capture_.release();

    std::vector<int> parameters;
#if LCF_HAS_STREAM_TIMEOUT
    parameters.push_back(cv::CAP_PROP_OPEN_TIMEOUT_MSEC);
    parameters.push_back(config_.open_timeout_ms);
    parameters.push_back(cv::CAP_PROP_READ_TIMEOUT_MSEC);
    parameters.push_back(config_.read_timeout_ms);
#else
    // A missing timeout property means a stalled camera blocks this thread; the
    // warning makes that visible instead of leaving a silent hang.
    LOG_WARN("OpenCV " << CV_VERSION
                       << " has no stream timeout properties, open/read timeouts are ignored");
#endif

    if (!capture_.open(config_.rtsp_url, cv::CAP_FFMPEG, parameters)) {
        if (error != nullptr) *error = "camera: cannot open " + mask_credentials(config_.rtsp_url);
        connected_ = false;
        return false;
    }

    // One frame in flight: a backlogged decoder would deliver stale images that
    // no timestamp offset can repair.
    capture_.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
    connected_ = true;
    next_reconnect_ts_ = 0.0;
    reconnect_delay_ms_ = config_.reconnect_delay_ms;
    LOG_INFO("camera connected: " << mask_credentials(config_.rtsp_url));
    return true;
}

bool CameraDevice::grab(CameraFrame *frame) {
    if (!connected_) {
        if (now_sec() < next_reconnect_ts_) return false;
        ++reconnect_count_;
        std::string error;
        if (!connect(&error)) {
            LOG_WARN(error << ", retry in " << reconnect_delay_ms_ << " ms");
            schedule_reconnect();
            return false;
        }
    }

    cv::Mat image;
    if (!capture_.read(image) || image.empty()) {
        LOG_WARN("camera stream lost: " << mask_credentials(config_.rtsp_url));
        connected_ = false;
        schedule_reconnect();
        return false;
    }

    frame->image = std::move(image);
    frame->ts = now_sec() - config_.latency_ms / 1000.0;
    frame->seq = ++seq_;
    return true;
}

void CameraDevice::close() {
    if (capture_.isOpened()) capture_.release();
    connected_ = false;
}

void CameraDevice::schedule_reconnect() {
    next_reconnect_ts_ = now_sec() + static_cast<double>(reconnect_delay_ms_) / 1000.0;
    reconnect_delay_ms_ = std::min(reconnect_delay_ms_ * 2, config_.reconnect_delay_max_ms);
}

}  // namespace lcf::camera
