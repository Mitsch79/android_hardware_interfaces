/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <libyuv/convert.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace v500::camera {

inline bool validNv21Layout(size_t width, size_t height, size_t stride, size_t length) {
    constexpr auto kIntMax = std::numeric_limits<int>::max();
    if (!width || !height || ((width | height) & 1) || stride < width || stride > kIntMax ||
        height > kIntMax) {
        return false;
    }
    const uint64_t rows = height + uint64_t{height} / 2;
    return stride <= length / rows;
}

inline int nv21ToI420(const uint8_t* input, size_t length, size_t stride, size_t width,
                     size_t height, uint8_t* y, size_t yStride, uint8_t* u, uint8_t* v,
                     size_t uvStride) {
    constexpr auto kIntMax = std::numeric_limits<int>::max();
    if (!input || !y || !u || !v || !validNv21Layout(width, height, stride, length) ||
        yStride < width || yStride > kIntMax || uvStride < width / 2 || uvStride > kIntMax) {
        return -EINVAL;
    }
    return libyuv::NV21ToI420(input, stride, input + stride * height, stride, y, yStride,
                             u, uvStride, v, uvStride, width, height);
}

}  // namespace v500::camera
