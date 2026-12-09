#include "lidar/device/lidar_device.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "common/infrastructure/log.h"
#include "common/infrastructure/time_util.h"

namespace {

constexpr int kReceiveTimeoutMs = 100;
constexpr double kAzimuthWrapDeg = 2.0;   // a backwards jump of this size starts a new scan
constexpr std::size_t kMaxDatagramBytes = 2048;

}  // namespace

namespace lcf::lidar {

using common::now_sec;

LidarDevice::LidarDevice(const LidarConfig &config) : config_(config) {}

LidarDevice::~LidarDevice() { close(); }

bool LidarDevice::open(std::string *error) {
    if (!decoder_.configure(config_.vertical_angles_deg, error)) return false;

    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_ < 0) {
        if (error != nullptr) *error = std::string("lidar: socket() failed: ") + std::strerror(errno);
        return false;
    }

    int reuse = 1;
    if (::setsockopt(socket_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) != 0) {
        LOG_WARN("lidar: SO_REUSEADDR failed: " << std::strerror(errno));
    }
    if (::setsockopt(socket_, SOL_SOCKET, SO_RCVBUF, &config_.receive_buffer_bytes,
                     sizeof(config_.receive_buffer_bytes)) != 0) {
        LOG_WARN("lidar: SO_RCVBUF " << config_.receive_buffer_bytes
                                     << " rejected: " << std::strerror(errno));
    }

    timeval timeout{};
    timeout.tv_sec = kReceiveTimeoutMs / 1000;
    timeout.tv_usec = (kReceiveTimeoutMs % 1000) * 1000;
    if (::setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) != 0) {
        LOG_WARN("lidar: SO_RCVTIMEO failed: " << std::strerror(errno));
    }

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<std::uint16_t>(config_.port));
    if (::inet_pton(AF_INET, config_.bind_ip.c_str(), &address.sin_addr) != 1) {
        if (error != nullptr) *error = "lidar: invalid bind_ip " + config_.bind_ip;
        close();
        return false;
    }
    if (::bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
        if (error != nullptr) {
            *error = "lidar: bind " + config_.bind_ip + ":" + std::to_string(config_.port) +
                     " failed: " + std::strerror(errno);
        }
        close();
        return false;
    }

    LOG_INFO("lidar listening on " << config_.bind_ip << ":" << config_.port);
    return true;
}

void LidarDevice::close() {
    if (socket_ >= 0) {
        ::close(socket_);
        socket_ = -1;
    }
    reset_scan();
}

void LidarDevice::reset_scan() {
    pending_.clear();
    scan_open_ = false;
    scan_start_ts_ = 0.0;
    last_packet_ts_ = 0.0;
    has_previous_azimuth_ = false;
}

bool LidarDevice::flush(LidarFrame *frame, bool force) {
    const std::size_t count = pending_.size();
    const double scan_ts = 0.5 * (scan_start_ts_ + last_packet_ts_);

    if (count < static_cast<std::size_t>(config_.min_points_per_scan)) {
        LOG_DEBUG("lidar: scan dropped, only " << count << " point(s)");
        reset_scan();
        return false;
    }

    // The scan buffer itself becomes the frame cloud, so no copy is made here.
    CloudPtr cloud = std::make_shared<Cloud>();
    cloud->points.swap(pending_);
    reset_scan();
    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = false;

    frame->cloud = cloud;
    frame->ts = scan_ts - config_.latency_ms / 1000.0;
    frame->seq = ++seq_;

    if (force) LOG_DEBUG("lidar: scan closed by timeout, " << count << " point(s)");
    return true;
}

bool LidarDevice::receive(LidarFrame *frame) {
    if (socket_ < 0) return false;

    // Bounded number of datagrams per call keeps the caller responsive to stop
    // requests even while a scan is still being assembled.
    for (int attempt = 0; attempt < 8; ++attempt) {
        std::uint8_t buffer[kMaxDatagramBytes];
        const ssize_t received = ::recvfrom(socket_, buffer, sizeof(buffer), 0, nullptr, nullptr);

        if (received < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                if (scan_open_ && now_sec() - scan_start_ts_ >= config_.scan_timeout_sec) {
                    return flush(frame, true);
                }
                if (!scan_open_) return false;  // nothing in flight, let the caller loop
                continue;                       // keep waiting for the rest of this scan
            }
            LOG_WARN("lidar: recvfrom failed: " << std::strerror(errno));
            return false;
        }

        double azimuth = 0.0;
        if (!decoder_.decode(buffer, static_cast<std::size_t>(received), &pending_, &azimuth)) {
            ++invalid_packets_;
            continue;
        }
        ++packets_;

        const double now = now_sec();
        if (!scan_open_) {
            scan_open_ = true;
            scan_start_ts_ = now;
            has_previous_azimuth_ = false;
        }
        last_packet_ts_ = now;

        // Velodyne azimuth increases through a revolution and then wraps; a
        // backwards jump therefore marks the scan boundary.
        if (has_previous_azimuth_ && azimuth < previous_azimuth_ - kAzimuthWrapDeg) {
            previous_azimuth_ = azimuth;
            return flush(frame, false);
        }
        previous_azimuth_ = azimuth;
        has_previous_azimuth_ = true;

        // Hard bound: a scan that never wraps must not grow without limit.
        if (pending_.size() > static_cast<std::size_t>(config_.max_points_per_scan)) {
            LOG_WARN("lidar: scan split at " << pending_.size() << " points");
            return flush(frame, true);
        }
    }
    return false;
}

}  // namespace lcf::lidar
