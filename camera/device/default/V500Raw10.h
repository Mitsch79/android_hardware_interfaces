// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace v500::camera {

struct OutputSize {
    int32_t width;
    int32_t height;
};

inline constexpr std::array<OutputSize, 3> kScaledSizes{{{640, 480}, {1280, 720}, {1920, 1080}}};

inline bool supportsScaledSize(uint32_t width, uint32_t height) {
    for (const auto& size : kScaledSizes) {
        if (static_cast<uint32_t>(size.width) == width &&
            static_cast<uint32_t>(size.height) == height) {
            return true;
        }
    }
    return false;
}

inline unsigned bayerSample(const uint8_t* row, unsigned x) {
    const auto* group = row + (x / 4) * 5;
    const unsigned offset = x % 4;
    return 4u * group[offset] + ((group[4] >> (2 * offset)) & 3u);
}

inline uint8_t luma(unsigned r, unsigned g, unsigned b) {
    return 16 + ((66 * r + 129 * g + 25 * b + 512) >> 10);
}

inline bool raw10ToI420(const uint8_t* input, size_t length, size_t stride, unsigned width,
                       unsigned height, uint8_t* y, size_t yStride, uint8_t* u, uint8_t* v,
                       size_t chromaStride) {
    if (!input || !y || !u || !v || width < 4 || width % 4 || height < 2 || height % 2 ||
        yStride < width || chromaStride < width / 2) {
        return false;
    }
    const size_t rowBytes = size_t{width} / 4 * 5;
    if (stride < rowBytes || rowBytes > length || height - 1 > (length - rowBytes) / stride) {
        return false;
    }

    for (unsigned row = 0; row < height; row += 2) {
        const uint8_t* upper = input + (row ? row - 1 : row + 1) * stride;
        const uint8_t* blue = input + row * stride;
        const uint8_t* red = blue + stride;
        const uint8_t* lower = input + (row + 2 < height ? row + 2 : row) * stride;
        uint8_t* topY = y + row * yStride;
        uint8_t* bottomY = topY + yStride;
        uint8_t* cb = u + row / 2 * chromaStride;
        uint8_t* cr = v + row / 2 * chromaStride;

        for (unsigned col = 0; col < width; col += 2) {
            const unsigned left = col ? col - 1 : col + 1;
            const unsigned right = col + 2 < width ? col + 2 : col;
            const unsigned b = bayerSample(blue, col);
            const unsigned gTop = bayerSample(blue, col + 1);
            const unsigned gBottom = bayerSample(red, col);
            const unsigned r = bayerSample(red, col + 1);
            const unsigned bRight = bayerSample(blue, right);
            const unsigned bBelow = bayerSample(lower, col);
            const unsigned rLeft = bayerSample(red, left);
            const unsigned rAbove = bayerSample(upper, col + 1);

            // Interpolate in the native Bayer grid before subsampling chroma.
            topY[col] = luma((r + rLeft + rAbove + bayerSample(upper, left) + 2) / 4,
                             (gTop + gBottom + bayerSample(blue, left) +
                              bayerSample(upper, col) + 2) / 4, b);
            topY[col + 1] = luma((r + rAbove + 1) / 2, gTop, (b + bRight + 1) / 2);
            bottomY[col] = luma((r + rLeft + 1) / 2, gBottom, (b + bBelow + 1) / 2);
            bottomY[col + 1] =
                    luma(r, (gTop + gBottom + bayerSample(red, right) +
                             bayerSample(lower, col + 1) + 2) / 4,
                         (b + bRight + bBelow + bayerSample(lower, right) + 2) / 4);

            const int green = (gTop + gBottom + 1) / 2;
            const int redValue = r;
            const int blueValue = b;
            cb[col / 2] = (128 * 1024 - 38 * redValue - 74 * green + 112 * blueValue + 512) >> 10;
            cr[col / 2] = (128 * 1024 + 112 * redValue - 94 * green - 18 * blueValue + 512) >> 10;
        }
    }
    return true;
}

}  // namespace v500::camera
