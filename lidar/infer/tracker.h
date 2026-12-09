#pragma once

// Inference layer: constant-velocity Kalman filter per object, with Hungarian
// data association and track lifecycle (miss counting, deletion).

#include <cstdint>
#include <vector>

#include <Eigen/Dense>

#include "lidar/config/lidar_config.h"
#include "lidar/database/lidar_result.h"

namespace lcf::lidar {

class Tracker {
public:
    explicit Tracker(const LidarConfig &config);

    // Advances all tracks by dt seconds, associates the detections and returns
    // the current object list (owned by the tracker until the next call).
    const std::vector<TrackedObject> &update(const std::vector<TrackedObject> &detections,
                                             double dt);

private:
    struct Track {
        int id = -1;
        Eigen::Matrix<double, 7, 1> state = Eigen::Matrix<double, 7, 1>::Zero();
        Eigen::Matrix<double, 7, 7> covariance = Eigen::Matrix<double, 7, 7>::Identity();
        Eigen::Vector3f size = Eigen::Vector3f::Zero();
        int point_count = 0;
        int missed = 0;
    };

    void initialize(const TrackedObject &detection, Track *track);
    void predict(Track *track, double dt) const;
    void correct(Track *track, const TrackedObject &detection) const;
    void publish(const Track &track, TrackedObject *object) const;

    LidarConfig config_;
    std::vector<Track> tracks_;
    std::vector<TrackedObject> published_;
    int next_id_ = 1;
};

}  // namespace lcf::lidar
