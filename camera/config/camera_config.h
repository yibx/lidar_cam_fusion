#pragma once

// Configuration layer: everything the camera chain needs, loaded from one JSON
// document and validated before any hardware is touched.

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace lcf::camera {

struct CameraConfig {
    bool enabled = true;

    // Device
    std::string rtsp_url;
    std::string rtsp_transport = "tcp";      // tcp / udp
    int open_timeout_ms = 5000;
    int read_timeout_ms = 3000;
    double latency_ms = 50.0;                // capture-to-timestamp offset
    int reconnect_delay_ms = 1000;
    int reconnect_delay_max_ms = 8000;

    // Channel
    std::size_t channel_capacity = 4;

    // Inference
    std::string engine_path = "weights/yolov8n.engine";
    std::string label_file;                  // optional, one label per line
    int input_width = 640;
    int input_height = 640;
    float conf_threshold = 0.35f;
    float nms_threshold = 0.45f;
    int max_detections = 64;
    std::vector<std::string> class_names;

    bool load(const nlohmann::json &document, std::string *error);
    bool validate(std::string *error) const;
};

}  // namespace lcf::camera
