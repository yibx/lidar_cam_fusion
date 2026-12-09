#include "fusion/publish/visual_publisher.h"

#include <cmath>
#include <cstdio>
#include <filesystem>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "common/infrastructure/log.h"
#include "fusion/manager/mode_controller.h"

namespace {

const cv::Scalar kColorMatched(255, 255, 0);    // cyan in BGR
const cv::Scalar kColorUnmatched(0, 220, 255);  // yellow
const cv::Scalar kColorAlarm(0, 0, 255);        // red
const cv::Scalar kColorStatic(200, 200, 200);   // grey

cv::Scalar object_color(const lcf::fusion::FusionObject &object) {
    if (object.alarm) return kColorAlarm;
    if (!object.matched) return kColorUnmatched;
    if (object.is_static) return kColorStatic;
    return kColorMatched;
}

}  // namespace

namespace lcf::fusion {

VisualPublisher::VisualPublisher(const FusionConfig &config) : config_(config) {}

bool VisualPublisher::init(std::string *error) {
    if (config_.save_interval <= 0) return true;
    std::error_code code;
    std::filesystem::create_directories(config_.save_directory, code);
    if (code) {
        if (error != nullptr) {
            *error = "visual: cannot create " + config_.save_directory + ": " + code.message();
        }
        return false;
    }
    return true;
}

void VisualPublisher::publish(const FusionResult &result) {
    cv::Mat canvas;
    if (result.has_image()) {
        canvas = render_image(result);
    } else if (config_.draw_bev) {
        canvas = render_bev(result);
    } else {
        return;
    }
    if (canvas.empty()) return;

    ++rendered_;
    show(canvas);
    save(canvas, rendered_);
}

cv::Mat VisualPublisher::render_image(const FusionResult &result) const {
    cv::Mat canvas = result.image.clone();

    for (const auto &object : result.objects) {
        if (!object.has_rect) continue;
        const cv::Scalar color = object_color(object);
        cv::rectangle(canvas, object.rect, color, 2);

        char text[96] = {0};
        std::snprintf(text, sizeof(text), "%s %.1fm", object.class_name.c_str(),
                      static_cast<double>(object.distance));
        const int baseline_y = std::max(static_cast<int>(object.rect.y) - 6, 14);
        cv::putText(canvas, text, cv::Point(static_cast<int>(object.rect.x), baseline_y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
    }

    int alarms = 0;
    for (const auto &object : result.objects) {
        if (object.alarm) ++alarms;
    }
    char banner[128] = {0};
    std::snprintf(banner, sizeof(banner), "mode=%s objects=%zu alarms=%d",
                  ModeController::name(result.mode), result.objects.size(), alarms);
    cv::putText(canvas, banner, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    return canvas;
}

cv::Mat VisualPublisher::render_bev(const FusionResult &result) const {
    const int side = 640;
    const int centre = side / 2;
    const double pixels_per_metre = (side / 2.0 - 20.0) / std::max(config_.bev_range, 1.0f);

    cv::Mat canvas(side, side, CV_8UC3, cv::Scalar(24, 24, 24));

    // Range rings at 10 m steps, plus the ego position.
    for (int metres = 10; metres <= static_cast<int>(config_.bev_range); metres += 10) {
        cv::circle(canvas, cv::Point(centre, centre),
                   static_cast<int>(metres * pixels_per_metre), cv::Scalar(60, 60, 60), 1);
        char label[16] = {0};
        std::snprintf(label, sizeof(label), "%dm", metres);
        cv::putText(canvas, label,
                    cv::Point(centre + 4, centre - static_cast<int>(metres * pixels_per_metre) + 12),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
    }
    cv::circle(canvas, cv::Point(centre, centre),
               static_cast<int>(config_.alarm_distance * pixels_per_metre), kColorAlarm, 1);
    cv::circle(canvas, cv::Point(centre, centre), 4, cv::Scalar(0, 255, 0), -1);

    for (const auto &object : result.objects) {
        // Lidar frame: x forward (up on screen), y left (left on screen).
        const cv::Point centre_px(
            centre - static_cast<int>(object.position.y() * pixels_per_metre),
            centre - static_cast<int>(object.position.x() * pixels_per_metre));
        const cv::Size2f size_px(static_cast<float>(object.size.x() * pixels_per_metre),
                                 static_cast<float>(object.size.y() * pixels_per_metre));
        const cv::RotatedRect rectangle(centre_px, size_px,
                                        -object.yaw * 180.0f / static_cast<float>(M_PI));
        cv::Point2f corners[4];
        rectangle.points(corners);
        for (int index = 0; index < 4; ++index) {
            cv::line(canvas, corners[index], corners[(index + 1) % 4], object_color(object), 2);
        }

        char label[64] = {0};
        std::snprintf(label, sizeof(label), "%.1fm", static_cast<double>(object.distance));
        cv::putText(canvas, label, cv::Point(centre_px.x + 6, centre_px.y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, object_color(object), 1, cv::LINE_AA);
    }

    char banner[128] = {0};
    std::snprintf(banner, sizeof(banner), "mode=%s objects=%zu (BEV, 1 grid = 10 m)",
                  ModeController::name(result.mode), result.objects.size());
    cv::putText(canvas, banner, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    return canvas;
}

void VisualPublisher::show(const cv::Mat &canvas) {
    if (!config_.show_window) return;
    if (!window_created_) {
        cv::namedWindow("lidar_cam_fusion", cv::WINDOW_NORMAL);
        window_created_ = true;
    }
    cv::imshow("lidar_cam_fusion", canvas);
    cv::waitKey(1);
}

void VisualPublisher::save(const cv::Mat &canvas, std::uint64_t index) const {
    if (config_.save_interval <= 0) return;
    if (index % static_cast<std::uint64_t>(config_.save_interval) != 0) return;

    char path[512] = {0};
    std::snprintf(path, sizeof(path), "%s/frame_%08llu.png", config_.save_directory.c_str(),
                  static_cast<unsigned long long>(index));
    if (!cv::imwrite(path, canvas)) LOG_WARN("visual: cannot write " << path);
}

void VisualPublisher::close() {
    if (window_created_) {
        cv::destroyWindow("lidar_cam_fusion");
        window_created_ = false;
    }
}

}  // namespace lcf::fusion
