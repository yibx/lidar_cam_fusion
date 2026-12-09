#include "camera/config/camera_config.h"

#include <algorithm>
#include <cctype>
#include <fstream>

namespace {

bool is_rtsp_url(const std::string &url) {
    std::string lower;
    lower.reserve(url.size());
    for (const char c : url) lower.push_back(static_cast<char>(std::tolower(c)));
    return lower.rfind("rtsp://", 0) == 0 || lower.rfind("rtsp", 0) == 0;
}

}  // namespace

namespace lcf::camera {

bool CameraConfig::load(const nlohmann::json &document, std::string *error) {
    try {
        enabled = document.value("enabled", enabled);
        rtsp_url = document.value("rtsp_url", rtsp_url);
        rtsp_transport = document.value("rtsp_transport", rtsp_transport);
        open_timeout_ms = document.value("open_timeout_ms", open_timeout_ms);
        read_timeout_ms = document.value("read_timeout_ms", read_timeout_ms);
        latency_ms = document.value("latency_ms", latency_ms);
        reconnect_delay_ms = document.value("reconnect_delay_ms", reconnect_delay_ms);
        reconnect_delay_max_ms = document.value("reconnect_delay_max_ms", reconnect_delay_max_ms);
        channel_capacity = document.value("channel_capacity", channel_capacity);
        engine_path = document.value("engine_path", engine_path);
        label_file = document.value("label_file", label_file);
        input_width = document.value("input_width", input_width);
        input_height = document.value("input_height", input_height);
        conf_threshold = document.value("conf_threshold", conf_threshold);
        nms_threshold = document.value("nms_threshold", nms_threshold);
        max_detections = document.value("max_detections", max_detections);
        if (document.contains("class_names")) {
            class_names = document.at("class_names").get<std::vector<std::string>>();
        }
    } catch (const std::exception &exception) {
        if (error != nullptr) *error = std::string("camera config: ") + exception.what();
        return false;
    }

    // A label file wins over the inline list: it keeps the table next to the model.
    if (!label_file.empty() && class_names.empty()) {
        std::ifstream input(label_file);
        if (!input) {
            if (error != nullptr) *error = "camera config: cannot read label file " + label_file;
            return false;
        }
        std::string line;
        while (std::getline(input, line)) {
            if (!line.empty()) class_names.push_back(line);
        }
    }
    return true;
}

bool CameraConfig::validate(std::string *error) const {
    if (!enabled) return true;
    if (!is_rtsp_url(rtsp_url)) {
        if (error != nullptr) *error = "camera config: rtsp_url must be an rtsp:// address";
        return false;
    }
    if (rtsp_transport != "tcp" && rtsp_transport != "udp") {
        if (error != nullptr) *error = "camera config: rtsp_transport must be tcp or udp";
        return false;
    }
    if (open_timeout_ms <= 0 || read_timeout_ms <= 0) {
        if (error != nullptr) *error = "camera config: timeouts must be positive";
        return false;
    }
    if (reconnect_delay_max_ms < reconnect_delay_ms) {
        if (error != nullptr) *error = "camera config: reconnect_delay_max_ms < reconnect_delay_ms";
        return false;
    }
    if (input_width <= 0 || input_height <= 0) {
        if (error != nullptr) *error = "camera config: invalid model input size";
        return false;
    }
    if (engine_path.empty()) {
        if (error != nullptr) *error = "camera config: engine_path is required";
        return false;
    }
    if (class_names.empty()) {
        if (error != nullptr) *error = "camera config: class_names (or label_file) required";
        return false;
    }
    if (channel_capacity == 0) {
        if (error != nullptr) *error = "camera config: channel_capacity must be >= 1";
        return false;
    }
    if (conf_threshold <= 0.0f || conf_threshold > 1.0f || nms_threshold <= 0.0f ||
        nms_threshold > 1.0f) {
        if (error != nullptr) *error = "camera config: thresholds must be in (0, 1]";
        return false;
    }
    return true;
}

}  // namespace lcf::camera
