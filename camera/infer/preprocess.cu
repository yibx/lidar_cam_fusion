#include "camera/infer/preprocess.h"

namespace {

__global__ void bgr_to_planar_rgb(const unsigned char *src, int width, int height, float *dst) {
    const int index = blockIdx.x * blockDim.x + threadIdx.x;
    const int pixels = width * height;
    if (index >= pixels) return;

    const unsigned char *pixel = src + index * 3;
    const float scale = 1.0f / 255.0f;
    dst[index] = static_cast<float>(pixel[2]) * scale;              // R
    dst[pixels + index] = static_cast<float>(pixel[1]) * scale;     // G
    dst[2 * pixels + index] = static_cast<float>(pixel[0]) * scale; // B
}

}  // namespace

namespace lcf::camera {

void launch_bgr_to_planar_rgb(const unsigned char *src_bgr, int width, int height,
                              float *dst_planar, cudaStream_t stream) {
    const int pixels = width * height;
    if (pixels <= 0) return;
    const int threads = 256;
    const int blocks = (pixels + threads - 1) / threads;
    bgr_to_planar_rgb<<<blocks, threads, 0, stream>>>(src_bgr, width, height, dst_planar);
}

}  // namespace lcf::camera
