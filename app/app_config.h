#pragma once

// Application layer configuration: one JSON document, three module configs.

#include <nlohmann/json.hpp>
#include <string>

#include "camera/config/camera_config.h"
#include "fusion/config/fusion_config.h"
#include "lidar/config/lidar_config.h"

namespace lcf::app {

struct AppConfig {
    camera::CameraConfig camera;
    lidar::LidarConfig lidar;
    fusion::FusionConfig fusion;

    std::string log_file = "logs/fusion.log";
    bool enable_log_file = true;
    int log_level = 2;   // 0 debug, 1 info, 2 warn, 3 error

    bool load(const std::string &path, std::string *error);
};

struct CommandLineOptions {
    std::string config_path = "config/fusion.json";
    bool lidar_only = false;
    bool camera_only = false;
    bool show_help = false;

    static bool parse(int argc, char **argv, CommandLineOptions *options, std::string *error);
    static void print_usage();
    void apply(AppConfig *config) const;
};

}  // namespace lcf::app
