#pragma once
// Minimal host-test stub: traffic_light.cpp 的纯像素主体只读取 Mat 的
// data/cols/rows/step/type，不需要链接 OpenCV。生产构建不使用本目录。
#include <cstddef>
#include <cstdint>

namespace cv {
constexpr int CV_8UC3 = 16;

struct Mat {
    uint8_t* data = nullptr;
    int cols = 0;
    int rows = 0;
    size_t step = 0;
    int type_code = CV_8UC3;

    bool empty() const { return data == nullptr || cols <= 0 || rows <= 0; }
    int type() const { return type_code; }
};
} // namespace cv
