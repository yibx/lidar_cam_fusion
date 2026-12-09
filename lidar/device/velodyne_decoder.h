#pragma once

// Device layer: Velodyne datagram -> points. This is the single place that
// knows the sensor's packet layout, so a different head only swaps this file.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "lidar/database/lidar_frame.h"

namespace lcf::lidar {

class VelodyneDecoder {
public:
    // Angles are the per-channel elevation table, in firing order, in degrees.
    bool configure(const std::vector<double> &vertical_angles_deg, std::string *error);
    bool configured() const { return configured_; }

    // Appends returns of one datagram and reports the azimuth of its last firing.
    // Returns false when the datagram is not a Velodyne data packet.
    bool decode(const std::uint8_t *data, std::size_t size, PointVector *points,
                double *last_azimuth_deg) const;

private:
    std::array<double, 16> elevation_rad_{};
    bool configured_ = false;
};

}  // namespace lcf::lidar
