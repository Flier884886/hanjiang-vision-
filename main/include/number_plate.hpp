#pragma once

#include <string>
#include <opencv2/opencv.hpp>

struct PlateResult {
    bool found = false;
    std::string text;      // 识别出的号码牌文本
    float confidence = 0.0f;
    cv::Rect box;          // 在输入图像坐标系中的框
};

// 显式加载外置数字模型；已加载时直接返回成功。只做初始化，不改变推理参数。
bool initNumberPlate();

// 输入 BGR 图像，输出号码牌识别结果
PlateResult processNumberPlate(const cv::Mat& bgrImage);
