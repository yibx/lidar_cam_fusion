#pragma once

// Application layer: builds the three managers, keeps them alive and shuts them
// down in the right order. main() only calls this.

#include "app/app_config.h"

#include <memory>

#include "camera/manager/camera_manager.h"
#include "camera/publish/camera_publisher.h"
#include "fusion/manager/fusion_manager.h"
#include "lidar/manager/lidar_manager.h"
#include "lidar/publish/lidar_publisher.h"

namespace lcf::app {

class Application {
public:
    explicit Application(const AppConfig &config);

    // Blocking; returns the process exit code.
    int run();

private:
    bool init(std::string *error);
    void monitor();

    AppConfig config_;
    camera::CameraPublisher camera_publisher_;
    lidar::LidarPublisher lidar_publisher_;
    std::unique_ptr<camera::CameraManager> camera_manager_;
    std::unique_ptr<lidar::LidarManager> lidar_manager_;
    std::unique_ptr<fusion::FusionManager> fusion_manager_;
};

}  // namespace lcf::app
