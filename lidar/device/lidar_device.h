#pragma once

// Device layer: UDP socket ownership, packet decoding and full-scan assembly.
// Emits one LidarFrame per revolution; never fabricates data.

#include <cstdint>
#include <string>

#include "lidar/config/lidar_config.h"
#include "lidar/database/lidar_frame.h"
#include "lidar/device/velodyne_decoder.h"

namespace lcf::lidar {

class LidarDevice {
public:
    explicit LidarDevice(const LidarConfig &config);
    ~LidarDevice();

    LidarDevice(const LidarDevice &) = delete;
    LidarDevice &operator=(const LidarDevice &) = delete;

    bool open(std::string *error);
    void close();

    // Blocks until one scan is complete or the receive timeout expires. Returns
    // false when no frame is ready, so the caller can check its stop flag.
    bool receive(LidarFrame *frame);

    std::uint64_t packets() const { return packets_; }
    std::uint64_t invalid_packets() const { return invalid_packets_; }
    bool opened() const { return socket_ >= 0; }

private:
    bool flush(LidarFrame *frame, bool force);
    void reset_scan();

    LidarConfig config_;
    VelodyneDecoder decoder_;
    int socket_ = -1;

    PointVector pending_;
    bool scan_open_ = false;
    double scan_start_ts_ = 0.0;
    double last_packet_ts_ = 0.0;
    double previous_azimuth_ = 0.0;
    bool has_previous_azimuth_ = false;
    std::uint64_t seq_ = 0;
    std::uint64_t packets_ = 0;
    std::uint64_t invalid_packets_ = 0;
};

}  // namespace lcf::lidar
