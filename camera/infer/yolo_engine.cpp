#include "camera/infer/yolo_engine.h"

#include <fstream>
#include <functional>
#include <numeric>

#include "camera/infer/preprocess.h"
#include "common/infrastructure/log.h"

#if NV_TENSORRT_MAJOR < 8 || (NV_TENSORRT_MAJOR == 8 && NV_TENSORRT_MINOR < 5)
#error "TensorRT >= 8.5 is required (enqueueV3 / setTensorAddress API)"
#endif

namespace {

// TensorRT 10 removed destroy() in favour of delete; both paths kept for build
// compatibility across the supported range.
template <typename T>
void trt_release(T *&object) {
#if NV_TENSORRT_MAJOR >= 10
    delete object;
#else
    if (object != nullptr) object->destroy();
#endif
    object = nullptr;
}

class TrtLogger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char *message) noexcept override {
        if (severity <= Severity::kWARNING) LOG_WARN("[tensorrt] " << message);
    }
};

bool check_cuda(cudaError_t status, const char *what, std::string *error) {
    if (status == cudaSuccess) return true;
    if (error != nullptr) *error = std::string("camera infer: ") + what + " failed: " +
                                   cudaGetErrorString(status);
    return false;
}

}  // namespace

namespace lcf::camera {

YoloEngine::YoloEngine() = default;

YoloEngine::~YoloEngine() { release(); }

bool YoloEngine::load(const std::string &engine_path, std::string *error) {
    release();

    std::ifstream input(engine_path, std::ios::binary);
    if (!input) {
        if (error != nullptr) *error = "camera infer: cannot open engine " + engine_path;
        return false;
    }
    input.seekg(0, std::ios::end);
    const std::size_t size = static_cast<std::size_t>(input.tellg());
    input.seekg(0, std::ios::beg);
    if (size == 0) {
        if (error != nullptr) *error = "camera infer: engine file is empty";
        return false;
    }
    std::vector<char> blob(size);
    input.read(blob.data(), static_cast<std::streamsize>(size));

    TrtLogger logger;
    runtime_ = nvinfer1::createInferRuntime(logger);
    if (runtime_ == nullptr) {
        if (error != nullptr) *error = "camera infer: cannot create TensorRT runtime";
        return false;
    }
    engine_ = runtime_->deserializeCudaEngine(blob.data(), blob.size());
    if (engine_ == nullptr) {
        if (error != nullptr) *error = "camera infer: engine deserialisation failed";
        release();
        return false;
    }
    context_ = engine_->createExecutionContext();
    if (context_ == nullptr) {
        if (error != nullptr) *error = "camera infer: cannot create execution context";
        release();
        return false;
    }

    const int tensor_count = engine_->getNbIOTensors();
    for (int index = 0; index < tensor_count; ++index) {
        const char *name = engine_->getIOTensorName(index);
        if (name == nullptr) continue;
        const nvinfer1::TensorIOMode mode = engine_->getTensorIOMode(name);
        const nvinfer1::Dims dims = engine_->getTensorShape(name);

        std::vector<int> shape;
        shape.reserve(static_cast<std::size_t>(dims.nbDims));
        for (int axis = 0; axis < dims.nbDims; ++axis) shape.push_back(dims.d[axis]);
        for (const int value : shape) {
            if (value <= 0) {
                if (error != nullptr) {
                    *error = "camera infer: engine has dynamic shapes, export a static engine";
                }
                release();
                return false;
            }
        }

        if (mode == nvinfer1::TensorIOMode::kINPUT) {
            if (shape.size() != 4) {
                if (error != nullptr) *error = "camera infer: input tensor must be NCHW";
                release();
                return false;
            }
            input_name_ = name;
            input_height_ = shape[2];
            input_width_ = shape[3];
        } else if (mode == nvinfer1::TensorIOMode::kOUTPUT) {
            output_name_ = name;
            output_dims_ = shape;
            output_elements_ = std::accumulate(shape.begin(), shape.end(), std::int64_t{1},
                                               std::multiplies<std::int64_t>());
        }
    }

    if (input_name_.empty() || output_name_.empty() || input_width_ <= 0 ||
        input_height_ <= 0 || output_elements_ <= 0) {
        if (error != nullptr) *error = "camera infer: engine is missing an input or output tensor";
        release();
        return false;
    }
    if (!allocate(error)) {
        release();
        return false;
    }

    LOG_INFO("camera infer: engine " << engine_path << " loaded, input " << input_width_ << "x"
                                     << input_height_ << ", output elements " << output_elements_);
    return true;
}

bool YoloEngine::allocate(std::string *error) {
    if (!check_cuda(cudaStreamCreate(&stream_), "cudaStreamCreate", error)) return false;

    const std::size_t staging_bytes =
        static_cast<std::size_t>(input_width_) * static_cast<std::size_t>(input_height_) * 3;
    const std::size_t input_bytes = staging_bytes * sizeof(float);
    const std::size_t output_bytes =
        static_cast<std::size_t>(output_elements_) * sizeof(float);

    if (!check_cuda(cudaMalloc(&device_staging_, staging_bytes), "cudaMalloc staging", error))
        return false;
    if (!check_cuda(cudaMalloc(&device_input_, input_bytes), "cudaMalloc input", error))
        return false;
    if (!check_cuda(cudaMalloc(&device_output_, output_bytes), "cudaMalloc output", error))
        return false;
    return true;
}

void YoloEngine::release() {
    trt_release(context_);
    trt_release(engine_);
    trt_release(runtime_);

    if (device_staging_ != nullptr) cudaFree(device_staging_);
    if (device_input_ != nullptr) cudaFree(device_input_);
    if (device_output_ != nullptr) cudaFree(device_output_);
    device_staging_ = nullptr;
    device_input_ = nullptr;
    device_output_ = nullptr;

    if (stream_ != nullptr) cudaStreamDestroy(stream_);
    stream_ = nullptr;

    input_name_.clear();
    output_name_.clear();
    output_dims_.clear();
    output_elements_ = 0;
}

bool YoloEngine::run(const cv::Mat &letterboxed_bgr, std::vector<float> *output,
                     std::vector<int> *output_dims, std::string *error) {
    if (!ready()) {
        if (error != nullptr) *error = "camera infer: engine not loaded";
        return false;
    }
    if (letterboxed_bgr.empty() || letterboxed_bgr.type() != CV_8UC3 ||
        letterboxed_bgr.cols != input_width_ || letterboxed_bgr.rows != input_height_ ||
        !letterboxed_bgr.isContinuous()) {
        if (error != nullptr) *error = "camera infer: input image does not match the engine";
        return false;
    }

    const std::size_t staging_bytes =
        static_cast<std::size_t>(input_width_) * static_cast<std::size_t>(input_height_) * 3;

    cudaMemcpyAsync(device_staging_, letterboxed_bgr.data, staging_bytes, cudaMemcpyHostToDevice,
                    stream_);
    launch_bgr_to_planar_rgb(static_cast<unsigned char *>(device_staging_), input_width_,
                             input_height_, static_cast<float *>(device_input_), stream_);

    context_->setTensorAddress(input_name_.c_str(), device_input_);
    context_->setTensorAddress(output_name_.c_str(), device_output_);
    if (!context_->enqueueV3(stream_)) {
        if (error != nullptr) *error = "camera infer: enqueueV3 failed";
        return false;
    }

    output->resize(static_cast<std::size_t>(output_elements_));
    cudaMemcpyAsync(output->data(), device_output_,
                    static_cast<std::size_t>(output_elements_) * sizeof(float),
                    cudaMemcpyDeviceToHost, stream_);
    if (!check_cuda(cudaStreamSynchronize(stream_), "cudaStreamSynchronize", error)) return false;

    *output_dims = output_dims_;
    return true;
}

}  // namespace lcf::camera
