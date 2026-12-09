#include "app/application.h"

#include <chrono>
#include <cstdlib>
#include <thread>

#include "common/infrastructure/log.h"
#include "common/infrastructure/signal_handler.h"

namespace lcf::app {

Application::Application(const AppConfig &config) : config_(config) {}

bool Application::init(std::string *error) {
    camera_manager_.reset(new camera::CameraManager(config_.camera, &camera_publisher_));
    lidar_manager_.reset(new lidar::LidarManager(config_.lidar, &lidar_publisher_));
    fusion_manager_.reset(new fusion::FusionManager(config_.fusion, config_.lidar.enabled,
                                                    config_.camera.enabled, &camera_publisher_,
                                                    &lidar_publisher_));

    if (!fusion_manager_->init(error)) return false;
    if (!lidar_manager_->start(error)) return false;
    if (!camera_manager_->start(error)) return false;
    if (!fusion_manager_->start(error)) return false;
    return true;
}

int Application::run() {
    std::string error;
    if (!init(&error)) {
        LOG_ERROR(error);
        return EXIT_FAILURE;
    }
    LOG_INFO("pipeline running, lidar " << (config_.lidar.enabled ? "on" : "off") << ", camera "
                                        << (config_.camera.enabled ? "on" : "off"));

    monitor();

    // Consumers first: stop the fusion loop before the producers go away.
    fusion_manager_->stop();
    camera_manager_->stop();
    lidar_manager_->stop();
    return EXIT_SUCCESS;
}

void Application::monitor() {
    while (!common::SignalHandler::stop_requested()) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        camera_manager_->print_status();
        lidar_manager_->print_status();
        fusion_manager_->print_status();
    }
    LOG_INFO("stop requested");
}

}  // namespace lcf::app
