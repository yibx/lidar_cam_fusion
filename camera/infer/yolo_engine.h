#pragma once

// Inference layer: TensorRT engine ownership. Only tensor plumbing lives here;
// letterboxing and NMS belong to CameraInfer.

#include <cstdint>
#include <string>
#include <vector>

#include <cuda_runtime.h>
#include <NvInfer.h>
#include <opencv2/core.hpp>

namespace lcf::camera {

class YoloEngine {
public:
    YoloEngine();
    ~YoloEngine();

    YoloEngine(const YoloEngine &) = delete;
    YoloEngine &operator=(const YoloEngine &) = delete;

    bool load(const std::string &engine_path, std::string *error);
    void release();

    bool ready() const { return context_ != nullptr; }
    int input_width() const { return input_width_; }
    int input_height() const { return input_height_; }

    // Runs one letterboxed BGR image and copies the raw output tensor back to
    // host memory, together with its dimensions.
    bool run(const cv::Mat &letterboxed_bgr, std::vector<float> *output,
             std::vector<int> *output_dims, std::string *error);

private:
    bool allocate(std::string *error);

    nvinfer1::IRuntime *runtime_ = nullptr;
    nvinfer1::ICudaEngine *engine_ = nullptr;
    nvinfer1::IExecutionContext *context_ = nullptr;

    std::string input_name_;
    std::string output_name_;
    int input_width_ = 0;
    int input_height_ = 0;
    std::vector<int> output_dims_;
    std::int64_t output_elements_ = 0;

    void *device_staging_ = nullptr;   // uint8 BGR input copy
    void *device_input_ = nullptr;     // float planar RGB tensor
    void *device_output_ = nullptr;    // float output tensor
    cudaStream_t stream_ = nullptr;
};

}  // namespace lcf::camera
