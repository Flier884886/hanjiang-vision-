#include "vision_logic.hpp"
#include <cstring>

namespace vision {

namespace {

Frame makeFrame(uint8_t category, uint8_t info)
{
    const Frame frame = {{FRAME_HDR0, category, info, FRAME_TAIL}};
    return frame;
}

Frame unknownFrame()
{
    return makeFrame(static_cast<uint8_t>('0'), static_cast<uint8_t>('0'));
}

Frame readyFrame()
{
    return makeFrame(static_cast<uint8_t>('3'), static_cast<uint8_t>('R'));
}

Frame startAckFrame()
{
    return makeFrame(static_cast<uint8_t>('3'), static_cast<uint8_t>('A'));
}

Frame resetAckFrame()
{
    //对端收到它才能确认相机已真正处理过 N
    return makeFrame(static_cast<uint8_t>('3'), static_cast<uint8_t>('N'));
}

//只把高置信度的123映射为路线字符，其余全部返回0
uint8_t routeSymbol(const PlateObservation& observation)
{
    if (!observation.found || !(observation.confidence >= PLATE_MIN_CONFIDENCE)) return 0;
    if (observation.text == "1") return static_cast<uint8_t>('n');
    if (observation.text == "2") return static_cast<uint8_t>('w');
    if (observation.text == "3") return static_cast<uint8_t>('h');
    return 0;
}

} //namespace

VisionController::VisionController(FrameWriter& writer)
    : writer_(writer),
      mode_(VisionMode::WAIT_FIRST_DIGIT),
      next_digit_ms_(0),
      next_ready_ms_(0)
{
}

void VisionController::start(uint64_t now_ms)
{
    mode_ = VisionMode::WAIT_FIRST_DIGIT;
    next_digit_ms_ = now_ms;
    next_ready_ms_ = 0;
}

bool VisionController::send(const Frame& frame)
{
    return writer_.writeFrame(frame.bytes, sizeof(frame.bytes));
}

bool VisionController::emitReady(uint64_t now_ms)
{
    // 即使本次写入失败也推进到下一周期，避免主循环在同一时刻忙等重试。
    next_ready_ms_ = now_ms + READY_INTERVAL_MS;
    return send(readyFrame());
}

bool VisionController::poll(uint64_t now_ms)
{
    if (mode_ != VisionMode::DIGIT_READY) return false;
    if (now_ms < next_ready_ms_) return false;
    emitReady(now_ms);
    return true;
}

bool VisionController::handleCommand(uint8_t command, uint64_t now_ms)
{
    
    if (command == static_cast<uint8_t>('s')) command = static_cast<uint8_t>('S');
    if (command == static_cast<uint8_t>('n')) command = static_cast<uint8_t>('N');

    if (command == static_cast<uint8_t>('N')) {
        // 任意状态都回到上电后的数字初始化等待；立即回 RESET_ACK，旧 READY/灯色失效。
        // ACK 与之后的 digit/READY 按同一 UART TX 顺序发出，电控据此建立新 epoch。
        mode_ = VisionMode::WAIT_FIRST_DIGIT;
        next_digit_ms_ = now_ms;
        next_ready_ms_ = 0;
        send(resetAckFrame());
        return true;
    }

    if (command == static_cast<uint8_t>('S')) {
        if (mode_ == VisionMode::WAIT_FIRST_DIGIT) {
            // 尚未实际输出过有效数字：不切换、不回 ACK。
            return false;
        }
        // DIGIT_READY -> LIGHT；已在 LIGHT 时重复 START 仍回 ACK，保持幂等。
        mode_ = VisionMode::LIGHT;
        send(startAckFrame());
        return true;
    }

    return false;
}

bool VisionController::digitSampleDue(uint64_t now_ms) const
{
    return (mode_ == VisionMode::WAIT_FIRST_DIGIT || mode_ == VisionMode::DIGIT_READY)
           && now_ms >= next_digit_ms_;
}

bool VisionController::readyDue(uint64_t now_ms) const
{
    return mode_ == VisionMode::DIGIT_READY && now_ms >= next_ready_ms_;
}

bool VisionController::sampleDigit(uint64_t now_ms, const PlateObservation& observation)
{
    if (!digitSampleDue(now_ms)) return false;

    // 固定间隔从本次采样时刻起算；处理延迟时只顺延，不补发突发帧。
    next_digit_ms_ = now_ms + DIGIT_SAMPLE_INTERVAL_MS;

    const uint8_t symbol = routeSymbol(observation);
    if (symbol == 0) {
        send(unknownFrame());
        return true;
    }

    const Frame digit = makeFrame(static_cast<uint8_t>('1'), symbol);
    if (!send(digit)) {
        // 没有实际写到串口不能算“输出过有效数字”，保持原状态等下个采样。
        return true;
    }

    if (mode_ == VisionMode::WAIT_FIRST_DIGIT) {
        mode_ = VisionMode::DIGIT_READY;
        next_ready_ms_ = now_ms;
        // 首次有效数字后立即发第一帧 READY，之后约每 200 ms 一次。
        emitReady(now_ms);
    }
    return true;
}

bool VisionController::sampleLight(LightColor color)
{
    if (mode_ != VisionMode::LIGHT) return false;

    Frame frame;
    if (color == LightColor::RED || color == LightColor::YELLOW) {
        frame = makeFrame(static_cast<uint8_t>('2'), static_cast<uint8_t>('e'));
    } else if (color == LightColor::GREEN) {
        frame = makeFrame(static_cast<uint8_t>('2'), static_cast<uint8_t>('r'));
    } else {
        frame = unknownFrame();
    }
    // 写入失败必须如实返回，不能把丢失的灯色帧报告为已发送。
    return send(frame);
}

CommandStream::CommandStream() : len_(0)
{
}

void CommandStream::reset()
{
    len_ = 0;
}

void CommandStream::feed(const uint8_t* data, size_t len, std::vector<uint8_t>& commands)
{
    if (!data || len == 0) return;

    for (size_t i = 0; i < len; ++i) {
        // drain() 后缓冲区要么为空，要么是未完成帧（短于 FRAME_MAX_LEN）。
        if (len_ >= sizeof(buffer_)) {
        
            std::memmove(buffer_, buffer_ + 1, len_ - 1);
            --len_;
        }
        buffer_[len_++] = data[i];
        drain(commands);
    }
}

void CommandStream::drain(std::vector<uint8_t>& commands)
{
    while (len_ > 0) {
        // 找到 AA 55；若只有末尾一个 AA，保留它等待下一个分片。
        size_t start = 0;
        while (start + 1 < len_ &&
               !(buffer_[start] == FRAME_HDR0 && buffer_[start + 1] == FRAME_HDR1)) {
            ++start;
        }
        if (start + 1 >= len_) {
            if (buffer_[len_ - 1] == FRAME_HDR0) {
                if (len_ > 1) {
                    buffer_[0] = FRAME_HDR0;
                    len_ = 1;
                }
            } else {
                len_ = 0;
            }
            return;
        }
        if (start > 0) {
            std::memmove(buffer_, buffer_ + start, len_ - start);
            len_ -= start;
        }
        if (len_ < 2) return;

        // 合法发送方的数据区与 CRC 已转义，原始 0D 只可能是帧尾。
        size_t end = 2;
        while (end < len_ && buffer_[end] != FRAME_TAIL) ++end;
        if (end >= len_) {
            if (len_ >= sizeof(buffer_)) {
                // 已到协议允许的最大长度仍没有帧尾，丢掉当前候选帧头后重新同步。
                std::memmove(buffer_, buffer_ + 1, len_ - 1);
                --len_;
                continue;
            }
            return; // 等后续分片
        }

        const size_t frame_len = end + 1;
        uint8_t payload[255];
        const uint16_t payload_len =
            unpack_frame(buffer_, static_cast<uint16_t>(frame_len), payload);
        if (payload_len == UNPACK_ERR) {
            // 假帧头/坏 CRC 不能把后面真正的命令一起吞掉，逐字节重同步。
            std::memmove(buffer_, buffer_ + 1, len_ - 1);
            --len_;
            continue;
        }

        if (payload_len == 1) {
            commands.push_back(payload[0]);
        }
        std::memmove(buffer_, buffer_ + frame_len, len_ - frame_len);
        len_ -= frame_len;
    }
}

} // namespace vision
