#pragma once

#include <cstdint>
#include <opencv2/opencv.hpp>

// 与视觉端/串口协议保持一致的红绿灯状态
enum class LightState : uint8_t {
    Red     = 0,
    Green   = 1,
    Yellow  = 2,
    Unknown = 3
};

// 输入 BGR 图像，输出当前帧原始红绿灯状态；无历史状态、无多帧投票。
// 注意：内部复用进程级Workspace，只能由主循环单线程串行调用，不可重入/并发。
LightState processTrafficLight(const cv::Mat& bgrImage);
