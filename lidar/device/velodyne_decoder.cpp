#include "lidar/device/velodyne_decoder.h"

#include <cmath>

namespace {

constexpr std::size_t kPacketBytes = 1206;
constexpr std::size_t kBlockBytes = 100;
constexpr int kBlocksPerPacket = 12;
constexpr int kChannelsPerBlock = 16;
constexpr int kFiringsPerBlock = 2;
constexpr double kAzimuthStepPerFiringDeg = 0.2;  // 0.4 deg per block, two firings
constexpr double kAzimuthUnitDeg = 0.01;          // raw azimuth is in 0.01 deg
constexpr float kDistanceUnitM = 0.002f;          // raw distance is in 2 mm
constexpr unsigned kMinRawDistance = 30;          // below ~6 cm is noise / no return

}  // namespace

namespace lcf::lidar {

bool VelodyneDecoder::configure(const std::vector<double> &vertical_angles_deg, std::string *error) {
    if (vertical_angles_deg.size() != static_cast<std::size_t>(kChannelsPerBlock)) {
        if (error != nullptr) *error = "velodyne decoder: 16 channel angles expected, got " +
                                       std::to_string(vertical_angles_deg.size());
        return false;
    }
    for (std::size_t channel = 0; channel < vertical_angles_deg.size(); ++channel) {
        elevation_rad_[channel] = vertical_angles_deg[channel] * M_PI / 180.0;
    }
    configured_ = true;
    return true;
}

bool VelodyneDecoder::decode(const std::uint8_t *data, std::size_t size, PointVector *points,
                             double *last_azimuth_deg) const {
    if (!configured_ || data == nullptr || points == nullptr) return false;
    if (size != kPacketBytes) return false;

    bool saw_block = false;
    double azimuth_end = 0.0;

    for (int block = 0; block < kBlocksPerPacket; ++block) {
        const std::uint8_t *raw_block = data + block * kBlockBytes;
        if (raw_block[0] != 0xFF || raw_block[1] != 0xEE) continue;  // not a data block
        saw_block = true;

        const unsigned raw_azimuth = static_cast<unsigned>(raw_block[2]) |
                                     (static_cast<unsigned>(raw_block[3]) << 8);
        const double block_azimuth = raw_azimuth * kAzimuthUnitDeg;

        for (int firing = 0; firing < kFiringsPerBlock; ++firing) {
            const double azimuth_deg = block_azimuth + firing * kAzimuthStepPerFiringDeg;
            const double azimuth = azimuth_deg * M_PI / 180.0;
            const double sin_az = std::sin(azimuth);
            const double cos_az = std::cos(azimuth);

            for (int channel = 0; channel < kChannelsPerBlock; ++channel) {
                const std::uint8_t *entry = raw_block + 4 + (firing * kChannelsPerBlock + channel) * 3;
                const unsigned raw_distance = static_cast<unsigned>(entry[0]) |
                                              (static_cast<unsigned>(entry[1]) << 8);
                if (raw_distance < kMinRawDistance) continue;

                const double range = raw_distance * kDistanceUnitM;
                const double elevation = elevation_rad_[static_cast<std::size_t>(channel)];
                const double horizontal = range * std::cos(elevation);

                PointT point;
                // Lidar frame: x forward, y left, z up. The sensor reports azimuth
                // clockwise, hence the negated sine.
                point.x = static_cast<float>(horizontal * cos_az);
                point.y = static_cast<float>(-horizontal * sin_az);
                point.z = static_cast<float>(range * std::sin(elevation));
                points->push_back(point);
            }
        }
        azimuth_end = block_azimuth + kFiringsPerBlock * kAzimuthStepPerFiringDeg;
    }

    if (!saw_block) return false;
    if (last_azimuth_deg != nullptr) *last_azimuth_deg = azimuth_end;
    return true;
}

}  // namespace lcf::lidar
