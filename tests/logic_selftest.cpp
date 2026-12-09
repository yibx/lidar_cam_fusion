// Offline self-check for the layers that can be verified without hardware:
// packet decoding, assignment, tracking, time pairing, single-sensor ranging,
// alarm latching and mode switching.
//
// Build: cmake -DBUILD_TESTS=ON .. && make logic_selftest && ./logic_selftest

#include <cmath>
#include <cstdio>
#include <vector>

#include <Eigen/Dense>

#include "camera/database/camera_result.h"
#include "fusion/channel/pair_channel.h"
#include "fusion/config/fusion_config.h"
#include "fusion/infer/alarm_filter.h"
#include "fusion/infer/fusion_infer.h"
#include "fusion/manager/mode_controller.h"
#include "lidar/config/lidar_config.h"
#include "lidar/database/lidar_result.h"
#include "lidar/device/velodyne_decoder.h"
#include "lidar/infer/hungarian.h"
#include "lidar/infer/tracker.h"

namespace {

int failures = 0;

void check(bool condition, const char *what) {
    std::printf("%s %s\n", condition ? "[ok]  " : "[FAIL]", what);
    if (!condition) ++failures;
}

// A 1206 byte Velodyne packet: 12 blocks stepping 4 degrees, one return on
// `channel` in the first firing of the first block.
std::vector<unsigned char> make_packet(double start_azimuth_deg, int channel,
                                       unsigned int raw_distance) {
    std::vector<unsigned char> packet(1206, 0);
    for (int block = 0; block < 12; ++block) {
        unsigned char *bytes = packet.data() + block * 100;
        bytes[0] = 0xFF;
        bytes[1] = 0xEE;
        const unsigned int azimuth =
            static_cast<unsigned int>(start_azimuth_deg * 100.0) + static_cast<unsigned int>(block * 400);
        bytes[2] = static_cast<unsigned char>(azimuth & 0xFF);
        bytes[3] = static_cast<unsigned char>((azimuth >> 8) & 0xFF);
    }
    unsigned char *entry = packet.data() + 4 + 3 * channel;
    entry[0] = static_cast<unsigned char>(raw_distance & 0xFF);
    entry[1] = static_cast<unsigned char>((raw_distance >> 8) & 0xFF);
    return packet;
}

void test_assignment() {
    const std::vector<std::vector<double>> square = {{1, 2, 3}, {2, 1, 3}, {3, 2, 1}};
    const auto pairs = lcf::lidar::solve_assignment(square);
    check(pairs.size() == 3 && pairs[0] == std::make_pair(0, 0) &&
              pairs[1] == std::make_pair(1, 1) && pairs[2] == std::make_pair(2, 2),
          "assignment: square matrix picks the diagonal");

    const std::vector<std::vector<double>> tall = {{1, 9}, {9, 1}, {2, 8}, {8, 2}};
    const auto tall_pairs = lcf::lidar::solve_assignment(tall);
    bool cheap = tall_pairs.size() == 2;
    for (const auto &pair : tall_pairs) {
        if (tall[static_cast<std::size_t>(pair.first)][static_cast<std::size_t>(pair.second)] > 2.0)
            cheap = false;
    }
    check(cheap, "assignment: 4x2 matrix uses the two cheap pairs");
}

void test_decoder() {
    lcf::lidar::LidarConfig config;
    config.load(nlohmann::json::object(), nullptr);
    lcf::lidar::VelodyneDecoder decoder;
    check(decoder.configure(config.vertical_angles_deg, nullptr), "decoder: VLP-16 table accepted");

    lcf::lidar::PointVector points;
    double azimuth = 0.0;
    auto packet = make_packet(0.0, 8, 5000);  // 10 m, channel 8 is +7 degrees
    check(decoder.decode(packet.data(), packet.size(), &points, &azimuth),
          "decoder: packet accepted");
    check(points.size() == 1, "decoder: exactly one return");
    if (points.size() == 1) {
        const double elevation = 7.0 * M_PI / 180.0;
        check(std::fabs(points[0].x - 10.0 * std::cos(elevation)) < 0.01, "decoder: x at azimuth 0");
        check(std::fabs(points[0].y) < 0.01, "decoder: y at azimuth 0");
        check(std::fabs(points[0].z - 10.0 * std::sin(elevation)) < 0.01,
              "decoder: z follows the channel elevation");
    }

    points.clear();
    packet = make_packet(90.0, 8, 5000);
    check(decoder.decode(packet.data(), packet.size(), &points, &azimuth),
          "decoder: 90 degree packet accepted");
    check(points.size() == 1 && points[0].y < -9.0,
          "decoder: azimuth 90 points to the right (y < 0)");

    std::vector<unsigned char> garbage(1206, 0);
    check(!decoder.decode(garbage.data(), garbage.size(), &points, &azimuth),
          "decoder: block flag missing is rejected");
    check(!decoder.decode(garbage.data(), 100, &points, &azimuth),
          "decoder: truncated datagram is rejected");
}

void test_tracker() {
    lcf::lidar::LidarConfig config;
    config.load(nlohmann::json::object(), nullptr);
    lcf::lidar::Tracker tracker(config);

    const std::vector<lcf::lidar::TrackedObject> *tracks = nullptr;
    for (int step = 0; step < 12; ++step) {
        lcf::lidar::TrackedObject detection;
        detection.center = Eigen::Vector3f(10.0f + 0.2f * static_cast<float>(step), 0.0f, 0.8f);
        detection.size = Eigen::Vector3f(1.0f, 1.0f, 1.7f);
        detection.point_count = 300;
        tracks = &tracker.update({detection}, 0.1);
    }
    check(tracks != nullptr && tracks->size() == 1, "tracker: one track survives");
    if (tracks != nullptr && tracks->size() == 1) {
        check(std::fabs((*tracks)[0].velocity.x() - 2.0f) < 0.6f,
              "tracker: velocity converges to 2 m/s");
        check((*tracks)[0].id == 1, "tracker: ids start at 1");
        check(!(*tracks)[0].is_static, "tracker: moving target is not flagged static");
    }
}

void test_pairing() {
    lcf::fusion::FusionConfig config;
    config.load(nlohmann::json::object(), nullptr);

    {
        lcf::fusion::PairChannel channel(config, false, true);
        lcf::camera::CameraResult camera;
        camera.ts = 1.0;
        channel.push_camera(camera);
        lcf::fusion::FusionInput input;
        check(channel.poll(&input, 10) && input.has_camera && !input.has_lidar,
              "pairing: camera-only deployment emits camera frames");
    }
    {
        lcf::fusion::PairChannel channel(config, true, true);
        lcf::camera::CameraResult camera;
        camera.ts = 1.05;
        lcf::lidar::LidarResult lidar;
        lidar.ts = 1.00;
        channel.push_camera(camera);
        channel.push_lidar(lidar);
        lcf::fusion::FusionInput input;
        check(channel.poll(&input, 10) && input.has_camera && input.has_lidar,
              "pairing: frames inside time_tolerance are paired");
    }
    {
        lcf::fusion::PairChannel channel(config, true, true);
        lcf::camera::CameraResult camera;
        camera.ts = 1.00;
        lcf::lidar::LidarResult lidar;
        lidar.ts = 1.30;
        channel.push_camera(camera);
        channel.push_lidar(lidar);
        lcf::fusion::FusionInput input;
        check(channel.poll(&input, 10) && input.has_lidar && !input.has_camera,
              "pairing: a stale camera frame degrades to lidar-only");
        check(channel.dropped() == 1, "pairing: stale frame is counted as dropped");
    }
}

void test_camera_only_range() {
    lcf::fusion::FusionConfig config;
    config.load(nlohmann::json::object(), nullptr);
    lcf::fusion::FusionInfer infer(config);
    check(infer.init(nullptr), "fusion infer: config accepted");

    lcf::camera::CameraResult camera;
    camera.ts = 2.0;
    lcf::camera::Detection2D detection;
    detection.box = cv::Rect2f(300.0f, 200.0f, 40.0f, 80.0f);
    detection.cls_id = 0;
    detection.label = "person";
    detection.score = 0.9f;
    camera.detections.push_back(detection);

    const auto result = infer.camera_only(camera);
    check(result.objects.size() == 1, "camera-only: one object produced");
    if (result.objects.size() == 1) {
        const double expected =
            config.camera_matrix(0, 0) * config.mono_known_height / detection.box.height;
        check(std::fabs(result.objects[0].distance - expected) < 0.01,
              "camera-only: pinhole range estimate");
        check(result.objects[0].class_name == "person", "camera-only: label carried over");
        check(!result.objects[0].proximity_warn, "camera-only: 17 m object is not a proximity warning");
    }
}

void test_alarm_latch() {
    lcf::fusion::FusionConfig config;
    config.load(nlohmann::json::object(), nullptr);
    lcf::fusion::AlarmFilter filter(config);

    lcf::fusion::FusionObject object;
    object.id = 7;
    object.class_name = "car";
    lcf::fusion::AlarmEvent event;

    object.distance = 4.0f;
    check(filter.evaluate(&object, 0.0, &event) && object.alarm, "alarm: raised on entry");
    check(event.id == 7 && std::fabs(event.distance - 4.0f) < 0.01f, "alarm: event carries identity");

    object.distance = 3.0f;
    check(!filter.evaluate(&object, 0.1, &event) && object.alarm,
          "alarm: latched while the object stays close");

    object.distance = 6.0f;
    check(!filter.evaluate(&object, 0.2, &event) && !object.alarm,
          "alarm: latch cleared beyond the reset distance");

    object.distance = 4.0f;
    check(filter.evaluate(&object, 0.3, &event), "alarm: raised again on re-entry");
}

void test_mode_controller() {
    using lcf::fusion::PipelineMode;
    lcf::fusion::ModeController controller(true, true, 0.0);
    check(controller.update(true, true, 1.0) == PipelineMode::kFusion, "mode: both healthy -> fusion");
    check(controller.update(true, false, 1.1) == PipelineMode::kLidarOnly,
          "mode: camera lost -> lidar_only");
    check(controller.update(false, true, 1.2) == PipelineMode::kCameraOnly,
          "mode: lidar lost -> camera_only");
    check(controller.update(false, false, 1.3) == PipelineMode::kCameraOnly,
          "mode: both lost keeps the previous mode");

    lcf::fusion::ModeController warming(true, true, 2.0);
    check(warming.update(true, true, 1.0) == PipelineMode::kWarmup, "mode: warmup window is respected");
}

}  // namespace

int main() {
    test_assignment();
    test_decoder();
    test_tracker();
    test_pairing();
    test_camera_only_range();
    test_alarm_latch();
    test_mode_controller();

    std::printf("\n%s (%d failure(s))\n", failures == 0 ? "ALL CHECKS PASSED" : "CHECKS FAILED",
                failures);
    return failures == 0 ? 0 : 1;
}
