#pragma once

// Publish layer: draws the fused frame (camera overlay or BEV) and pushes it to
// the display or to disk. No detection logic lives here.

#include <cstdint>
#include <string>

#include <opencv2/core.hpp>

#include "fusion/config/fusion_config.h"
#include "fusion/database/fusion_types.h"

namespace lcf::fusion {

class VisualPublisher {
public:
    explicit VisualPublisher(const FusionConfig &config);

    bool init(std::string *error);
    void publish(const FusionResult &result);
    void close();

    std::uint64_t rendered() const { return rendered_; }

private:
    cv::Mat render_image(const FusionResult &result) const;
    cv::Mat render_bev(const FusionResult &result) const;
    void show(const cv::Mat &canvas);
    void save(const cv::Mat &canvas, std::uint64_t index) const;

    FusionConfig config_;
    bool window_created_ = false;
    std::uint64_t rendered_ = 0;
};

}  // namespace lcf::fusion
