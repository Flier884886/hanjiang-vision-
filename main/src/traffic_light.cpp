// -----------------------------------------------------------
// traffic_light.cpp - 红绿灯识别
//-------------------------------------------------------------
#include "traffic_light.hpp"

#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdint>

using namespace cv;

namespace {

constexpr int kW = 160;
constexpr int kH = 120;

constexpr LightState Warm = LightState::Red;

constexpr int minarea = 6;

struct Blob {
    double area = 0;
    bool found = false;
};

struct ColorMasks {
    Mat warm;
    Mat green;
};

struct PreparedFrame {
    Mat roiBgr;
    Mat hsv;
};


PreparedFrame prepareFrame(const Mat& bgrImage)
{
    PreparedFrame frame;

    resize(bgrImage, frame.roiBgr, Size(kW, kH), 0, 0, INTER_AREA);
    cvtColor(frame.roiBgr, frame.hsv, COLOR_BGR2HSV);

    return frame;
}

void closeMask(Mat& mask)
{
    static Mat scratch;
    if (scratch.rows != mask.rows || scratch.cols != mask.cols ||
        scratch.type() != CV_8UC1) {
        scratch.create(mask.rows, mask.cols, CV_8UC1);
    }

    const int rows = mask.rows;
    const int cols = mask.cols;
    uint8_t* const m = mask.data;
    uint8_t* const tmp = scratch.data;

    for (int y = 0; y < rows; ++y) {
        for (int x = 0; x < cols; ++x) {
            uint8_t any = 0u;
            for (int dy = -1; dy <= 1 && !any; ++dy) {
                const int yy = y + dy;
                if (yy < 0 || yy >= rows) continue;
                for (int dx = -1; dx <= 1; ++dx) {
                    const int xx = x + dx;
                    if (xx >= 0 && xx < cols && m[yy * cols + xx] != 0u) {
                        any = 1u;
                        break;
                    }
                }
            }
            tmp[y * cols + x] = any;
        }
    }

    for (int y = 0; y < rows; ++y) {
        for (int x = 0; x < cols; ++x) {
            uint8_t all = 1u;
            for (int dy = -1; dy <= 1 && all; ++dy) {
                const int yy = y + dy;
                if (yy < 0 || yy >= rows) continue;
                for (int dx = -1; dx <= 1; ++dx) {
                    const int xx = x + dx;
                    if (xx >= 0 && xx < cols && tmp[yy * cols + xx] == 0u) {
                        all = 0u;
                        break;
                    }
                }
            }
            m[y * cols + x] = all;
        }
    }
}

ColorMasks makeColorMasks(const Mat& hsv)
{
    ColorMasks masks;

    Mat maskWarm1, maskWarm2;
    inRange(hsv, Scalar(0,   70, 60), Scalar(35,  255, 255), maskWarm1);
    inRange(hsv, Scalar(165, 70, 60), Scalar(180, 255, 255), maskWarm2);
    bitwise_or(maskWarm1, maskWarm2, masks.warm);

    inRange(hsv, Scalar(46, 70, 60), Scalar(95, 255, 255), masks.green);

    closeMask(masks.warm);
    closeMask(masks.green);
    return masks;
}

Blob findLargestBlob(const Mat& mask, int minArea)
{
    Blob b;

    Mat labels, stats, centroids;
    int n = connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);

    int best = -1;
    double bestArea = 0;
    for (int i = 1; i < n; ++i) {
        double area = stats.at<int>(i, CC_STAT_AREA);
        if (area >= minArea && area > bestArea) {
            best = i;
            bestArea = area;
        }
    }

    if (best >= 0) {
        b.found = true;
        b.area = bestArea;
    }
    return b;
}

LightState decide(const Blob& warm, const Blob& green)
{
    if (!warm.found && !green.found) return LightState::Unknown;

    if (warm.found && green.found) {
        if (warm.area >= green.area * 1.5) return Warm;
        if (green.area >= warm.area * 1.5) return LightState::Green;
        return LightState::Unknown;
    }

    return warm.found ? Warm : LightState::Green;
}

// 漏检时先沿用上次结果，超过 LOST_SEC 才判未知。
constexpr double HOLD_SEC      = 0.10;
constexpr double LOST_SEC      = 0.50;
constexpr double LONG_HOLD_SEC = 0.25;

class SequenceValidator {
public:
    LightState update(LightState detected, double nowSec)
    {
        if (detected == LightState::Unknown) {
            if (nowSec - lastValidTime_ > LOST_SEC)
                confirmed_ = LightState::Unknown;
            return confirmed_;
        }

        lastValidTime_ = nowSec;

        if (confirmed_ == LightState::Unknown)
            return tryConfirm(detected, nowSec, HOLD_SEC);

        if (detected == confirmed_) {
            candidate_ = detected;
            candidateSince_ = nowSec;
            return confirmed_;
        }

        if (detected == nextState(confirmed_))
            return tryConfirm(detected, nowSec, HOLD_SEC);

        return tryConfirm(detected, nowSec, LONG_HOLD_SEC);
    }

private:
    LightState tryConfirm(LightState detected, double nowSec, double hold)
    {
        if (detected != candidate_) {
            candidate_ = detected;
            candidateSince_ = nowSec;
        }
        if (nowSec - candidateSince_ >= hold)
            confirmed_ = detected;
        return confirmed_;
    }

    static LightState nextState(LightState s)
    {
        if (s == Warm) return LightState::Green;
        if (s == LightState::Green) return Warm;
        return LightState::Unknown;
    }

    LightState confirmed_ = LightState::Unknown;
    LightState candidate_ = LightState::Unknown;
    double candidateSince_ = 0.0;
    double lastValidTime_ = 0.0;
};

} // namespace


LightState processTrafficLight(const cv::Mat& bgrImage)
{
    if (bgrImage.empty() || bgrImage.type() != CV_8UC3) {
        return LightState::Unknown;
    }

    // 状态机跨帧保存
    static SequenceValidator validator;

    PreparedFrame frame = prepareFrame(bgrImage);

    ColorMasks masks = makeColorMasks(frame.hsv);
    LightState detected = decide(findLargestBlob(masks.warm, minarea),
                                 findLargestBlob(masks.green, minarea));

    // 用系统单调时钟作为 nowSec
    double now = static_cast<double>(cv::getTickCount()) / cv::getTickFrequency();
    return validator.update(detected, now);
}
