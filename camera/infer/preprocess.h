#pragma once

// Inference layer: device-side preprocessing. Declared separately so nvcc only
// sees CUDA types and the rest of the camera chain never includes them.

#include <cuda_runtime.h>

namespace lcf::camera {

// De-interleaves a BGR uint8 image into a normalised RGB planar float tensor of
// exactly width*height*3 elements (plane order R, G, B).
void launch_bgr_to_planar_rgb(const unsigned char *src_bgr, int width, int height,
                              float *dst_planar, cudaStream_t stream);

}  // namespace lcf::camera
