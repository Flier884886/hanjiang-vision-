#pragma once

// 纯 C++ 的视觉协议与状态机。
// 本文件不包含 MaixCDK、OpenCV 或任何板级调用，主机端可以直接编译测试。

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "datapacking.hpp"

namespace vision {

constexpr uint64_t DIGIT_SAMPLE_INTERVAL_MS = 100;
constexpr uint64_t READY_INTERVAL_MS = 200;
constexpr float    PLATE_MIN_CONFIDENCE = 0.65f;
constexpr size_t   STATUS_FRAME_LEN = 4;

struct Frame {
    uint8_t bytes[STATUS_FRAME_LEN];
};

// 运行时把一帧完整写入串口；只有 writeFrame 返回 true 才算实际输出成功。
class FrameWriter {
public:
    virtual ~FrameWriter() {}
    virtual bool writeFrame(const uint8_t* data, size_t len) = 0;
};

struct PlateObservation {
    bool found;
    std::string text;
    float confidence;

    PlateObservation() : found(false), confidence(0.0f) {}
    PlateObservation(bool is_found, const std::string& label, float score)
        : found(is_found), text(label), confidence(score) {}
};

// 数值与板端 traffic_light.hpp 的 LightState 一致，由主程序做显式映射。
enum class LightColor : uint8_t {
    RED = 0,
    GREEN = 1,
    YELLOW = 2,
    UNKNOWN = 3
};

enum class VisionMode : uint8_t {
    WAIT_FIRST_DIGIT, // 已通过硬件/模型启动检查，尚未实际输出有效数字
    DIGIT_READY,      // 已锁存首次有效数字，持续数字采样并发送 READY
    LIGHT             // START 已接受，只发送原始灯色/未知
};

class VisionController {
public:
    explicit VisionController(FrameWriter& writer);

    // 进入等待首个有效数字的状态；首次采样时刻为 now_ms。
    void start(uint64_t now_ms);

    // 周期发送 READY。仅在 DIGIT_READY 阶段生效。
    bool poll(uint64_t now_ms);

    // 只识别 S/s（开始）与 N/n（数字初始化复位），其余载荷一律忽略。
    // 返回 true 表示命令被接受（S）或执行了数字复位（N）。
    bool handleCommand(uint8_t command, uint64_t now_ms);

    // DIGIT 两个阶段共用的 100 ms 数字采样入口。
    // 尚未到采样时刻或当前为 LIGHT 时返回 false。
    // 有效数字写串口成功后才锁存 DIGIT_READY，并立即补发首帧 READY。
    bool sampleDigit(uint64_t now_ms, const PlateObservation& observation);

    // LIGHT 阶段每处理一帧调用一次，不节流、不投票。
    bool sampleLight(LightColor color);

    bool digitSampleDue(uint64_t now_ms) const;
    bool readyDue(uint64_t now_ms) const;

    VisionMode mode() const { return mode_; }
    uint64_t nextDigitSampleMs() const { return next_digit_ms_; }
    uint64_t nextReadyMs() const { return next_ready_ms_; }

private:
    bool send(const Frame& frame);
    bool emitReady(uint64_t now_ms);

    FrameWriter& writer_;
    VisionMode mode_;
    uint64_t next_digit_ms_;
    uint64_t next_ready_ms_;
};

// 收到的是一段连续字节流；内部保留未完成帧，兼容任意分片、粘包与噪声。
class CommandStream {
public:
    CommandStream();

    // 把完整解包且 payload 长度恰为 1 的命令字节依次追加到 commands。
    // CRC/转义/长度/帧头帧尾校验由 datapacking.hpp 的 unpack_frame 完成。
    void feed(const uint8_t* data, size_t len, std::vector<uint8_t>& commands);
    void reset();

private:
    void drain(std::vector<uint8_t>& commands);

    uint8_t buffer_[FRAME_MAX_LEN];
    size_t len_;
};

} // namespace vision
