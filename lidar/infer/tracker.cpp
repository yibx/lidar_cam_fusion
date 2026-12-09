#include "lidar/infer/tracker.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "lidar/infer/hungarian.h"

namespace {

constexpr int kStateDim = 7;  // x, y, z, yaw, vx, vy, vz

double wrap_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

// Process noise: how much a real vehicle may deviate from constant velocity in
// one step. Small enough to smooth, large enough to follow a lane change.
Eigen::Matrix<double, kStateDim, kStateDim> process_noise(double dt) {
    Eigen::Matrix<double, kStateDim, kStateDim> noise =
        Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
    const double position_variance = 0.04 * dt;
    const double velocity_variance = 0.25 * dt;
    const double yaw_variance = 0.03 * dt;
    noise(0, 0) = position_variance;
    noise(1, 1) = position_variance;
    noise(2, 2) = position_variance;
    noise(3, 3) = yaw_variance;
    noise(4, 4) = velocity_variance;
    noise(5, 5) = velocity_variance;
    noise(6, 6) = velocity_variance;
    return noise;
}

// Measurement noise of a clustered box: position from the point centroid,
// heading from the principal axis.
Eigen::Matrix<double, 4, 4> measurement_noise() {
    Eigen::Matrix<double, 4, 4> noise = Eigen::Matrix<double, 4, 4>::Zero();
    noise(0, 0) = 0.0225;  // 0.15 m
    noise(1, 1) = 0.0225;
    noise(2, 2) = 0.0225;
    noise(3, 3) = 0.01;    // 0.1 rad
    return noise;
}

}  // namespace

namespace lcf::lidar {

Tracker::Tracker(const LidarConfig &config) : config_(config) {}

void Tracker::initialize(const TrackedObject &detection, Track *track) {
    track->id = next_id_++;
    track->state.setZero();
    track->state(0) = detection.center.x();
    track->state(1) = detection.center.y();
    track->state(2) = detection.center.z();
    track->state(3) = wrap_angle(detection.yaw);
    track->covariance = Eigen::Matrix<double, kStateDim, kStateDim>::Identity() * 0.5;
    track->size = detection.size;
    track->point_count = detection.point_count;
    track->missed = 0;
}

void Tracker::predict(Track *track, double dt) const {
    track->state(0) += track->state(4) * dt;
    track->state(1) += track->state(5) * dt;
    track->state(2) += track->state(6) * dt;

    Eigen::Matrix<double, kStateDim, kStateDim> transition =
        Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
    transition(0, 4) = dt;
    transition(1, 5) = dt;
    transition(2, 6) = dt;

    track->covariance =
        transition * track->covariance * transition.transpose() + process_noise(dt);
}

void Tracker::correct(Track *track, const TrackedObject &detection) const {
    Eigen::Matrix<double, 4, kStateDim> observation = Eigen::Matrix<double, 4, kStateDim>::Zero();
    observation(0, 0) = 1.0;
    observation(1, 1) = 1.0;
    observation(2, 2) = 1.0;
    observation(3, 3) = 1.0;

    Eigen::Matrix<double, 4, 1> measurement;
    measurement << detection.center.x(), detection.center.y(), detection.center.z(),
        track->state(3) + wrap_angle(detection.yaw - track->state(3));

    const Eigen::Matrix<double, 4, 1> innovation = measurement - observation * track->state;
    const Eigen::Matrix<double, 4, 4> innovation_covariance =
        observation * track->covariance * observation.transpose() + measurement_noise();
    const Eigen::Matrix<double, kStateDim, 4> gain =
        track->covariance * observation.transpose() * innovation_covariance.inverse();

    track->state += gain * innovation;
    track->state(3) = wrap_angle(track->state(3));
    track->covariance =
        (Eigen::Matrix<double, kStateDim, kStateDim>::Identity() - gain * observation) *
        track->covariance;

    track->size = detection.size;
    track->point_count = detection.point_count;
    track->missed = 0;
}

void Tracker::publish(const Track &track, TrackedObject *object) const {
    object->id = track.id;
    object->center = track.state.head<3>().cast<float>();
    object->velocity = track.state.tail<3>().cast<float>();
    object->yaw = static_cast<float>(track.state(3));
    object->size = track.size;
    object->point_count = track.point_count;
    object->is_static = object->velocity.norm() < config_.static_velocity_threshold;
}

const std::vector<TrackedObject> &Tracker::update(const std::vector<TrackedObject> &detections,
                                                 double dt) {
    const double step = std::min(std::max(dt, config_.track_dt_min), config_.track_dt_max);
    for (auto &track : tracks_) predict(&track, step);

    // Cost = distance between predicted position and detection centre; pairs
    // beyond the gate are forbidden by an infinite cost.
    std::vector<std::vector<double>> cost(tracks_.size(),
                                          std::vector<double>(detections.size(), 1e6));
    for (std::size_t row = 0; row < tracks_.size(); ++row) {
        for (std::size_t column = 0; column < detections.size(); ++column) {
            const double distance =
                (tracks_[row].state.head<3>() - detections[column].center.cast<double>().head<3>())
                    .norm();
            if (distance <= config_.association_gate) cost[row][column] = distance;
        }
    }

    std::vector<int> detection_owner(detections.size(), -1);
    std::vector<bool> track_matched(tracks_.size(), false);
    for (const auto &pair : solve_assignment(cost)) {
        const std::size_t row = static_cast<std::size_t>(pair.first);
        const std::size_t column = static_cast<std::size_t>(pair.second);
        if (cost[row][column] >= 1e6) continue;  // gate rejected the pair
        correct(&tracks_[row], detections[column]);
        detection_owner[column] = static_cast<int>(row);
        track_matched[row] = true;
    }

    for (std::size_t column = 0; column < detections.size(); ++column) {
        if (detection_owner[column] >= 0) continue;
        Track track;
        initialize(detections[column], &track);
        tracks_.push_back(track);
        track_matched.push_back(true);
    }

    // Unmatched tracks coast for a few frames, then disappear.
    for (std::size_t index = tracks_.size(); index-- > 0;) {
        if (index < track_matched.size() && track_matched[index]) continue;
        if (++tracks_[index].missed > config_.max_missed_frames) {
            tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(index));
        }
    }

    published_.clear();
    published_.reserve(tracks_.size());
    for (const auto &track : tracks_) {
        TrackedObject object;
        publish(track, &object);
        published_.push_back(object);
    }
    return published_;
}

}  // namespace lcf::lidar
