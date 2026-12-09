#include "app/app_config.h"

#include <cstdio>
#include <filesystem>
#include <fstream>

#include "common/infrastructure/log.h"

namespace lcf::app {

bool AppConfig::load(const std::string &path, std::string *error) {
    std::ifstream input(path);
    if (!input) {
        if (error != nullptr) *error = "cannot open configuration " + path;
        return false;
    }

    nlohmann::json document;
    try {
        input >> document;
    } catch (const std::exception &exception) {
        if (error != nullptr) *error = std::string("configuration is not valid JSON: ") + exception.what();
        return false;
    }

    try {
        log_file = document.value("log_file", log_file);
        enable_log_file = document.value("enable_log_file", enable_log_file);
        log_level = document.value("log_level", log_level);
    } catch (const std::exception &exception) {
        if (error != nullptr) *error = std::string("configuration: ") + exception.what();
        return false;
    }

    if (!camera.load(document.value("camera", nlohmann::json::object()), error)) return false;
    if (!lidar.load(document.value("lidar", nlohmann::json::object()), error)) return false;
    if (!fusion.load(document.value("fusion", nlohmann::json::object()), error)) return false;

    if (!camera.validate(error)) return false;
    if (!lidar.validate(error)) return false;
    if (!fusion.validate(error)) return false;

    if (!lidar.enabled && !camera.enabled) {
        if (error != nullptr) *error = "at least one of lidar.enabled / camera.enabled must be true";
        return false;
    }
    if (log_level < 0 || log_level > 3) {
        if (error != nullptr) *error = "log_level must be 0..3";
        return false;
    }

    if (enable_log_file) {
        std::error_code code;
        const std::filesystem::path log_path(log_file);
        if (log_path.has_parent_path()) {
            std::filesystem::create_directories(log_path.parent_path(), code);
        }
        if (code) {
            if (error != nullptr) *error = "cannot prepare log directory: " + code.message();
            return false;
        }
    }
    return true;
}

bool CommandLineOptions::parse(int argc, char **argv, CommandLineOptions *options, std::string *error) {
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "-c" || argument == "--config") {
            if (index + 1 >= argc) {
                if (error != nullptr) *error = "missing value for " + argument;
                return false;
            }
            options->config_path = argv[++index];
        } else if (argument == "--lidar-only") {
            options->lidar_only = true;
        } else if (argument == "--camera-only") {
            options->camera_only = true;
        } else if (argument == "-h" || argument == "--help") {
            options->show_help = true;
        } else {
            if (error != nullptr) *error = "unknown argument " + argument;
            return false;
        }
    }
    if (options->lidar_only && options->camera_only) {
        if (error != nullptr) *error = "--lidar-only and --camera-only are mutually exclusive";
        return false;
    }
    return true;
}

void CommandLineOptions::print_usage() {
    std::printf(
        "lidar_cam_fusion - lidar/camera collision warning pipeline\n"
        "usage: lidar_cam_fusion [options]\n"
        "  -c, --config <path>   configuration file (default config/fusion.json)\n"
        "      --lidar-only      run the lidar chain only\n"
        "      --camera-only     run the camera chain only\n"
        "  -h, --help            print this help\n");
}

void CommandLineOptions::apply(AppConfig *config) const {
    if (lidar_only) {
        config->camera.enabled = false;
    }
    if (camera_only) {
        config->lidar.enabled = false;
    }
}

}  // namespace lcf::app
