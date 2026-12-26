#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <iostream>
#include <string>
#include <vector>

#include "datapacking.hpp"
#include "vision_logic.hpp"

namespace {

using Frame = std::vector<uint8_t>;
using vision::FrameWriter;
using vision::LightColor;
using vision::PlateObservation;
using vision::VisionController;
using vision::VisionMode;

int g_checks = 0;
int g_tests = 0;

#define CHECK(cond)                                                           \
    do {                                                                      \
        ++g_checks;                                                           \
        if (!(cond)) {                                                        \
            std::cerr << "FAIL at " << __FILE__ << ":" << __LINE__ << ": "   \
                      << #cond << std::endl;                                  \
            std::exit(1);                                                     \
        }                                                                     \
    } while (0)

const Frame UNKNOWN = {0xAA, 0x30, 0x30, 0x0D};
const Frame D1 = {0xAA, 0x31, 0x6E, 0x0D};
const Frame D2 = {0xAA, 0x31, 0x77, 0x0D};
const Frame D3 = {0xAA, 0x31, 0x68, 0x0D};
const Frame READY = {0xAA, 0x33, 0x52, 0x0D};
const Frame ACK = {0xAA, 0x33, 0x41, 0x0D};
const Frame RESET_ACK = {0xAA, 0x33, 0x4E, 0x0D};
const Frame LIGHT_RED_OR_YELLOW = {0xAA, 0x32, 0x65, 0x0D};
const Frame LIGHT_GREEN = {0xAA, 0x32, 0x72, 0x0D};

PlateObservation valid(const char* text, float confidence)
{
    return PlateObservation(true, text, confidence);
}

class MockWriter : public FrameWriter {
public:
    bool writeFrame(const uint8_t* data, size_t len) override
    {
        ++attempts;
        if (failures_remaining > 0) {
            --failures_remaining;
            return false;
        }
        frames.push_back(Frame(data, data + len));
        return true;
    }

    void clear()
    {
        frames.clear();
        attempts = 0;
    }

    std::vector<Frame> frames;
    int failures_remaining = 0;
    int attempts = 0;
};

void expectFrames(const MockWriter& writer, std::initializer_list<Frame> expected)
{
    CHECK(writer.frames.size() == expected.size());
    size_t index = 0;
    for (const Frame& frame : expected) {
        CHECK(writer.frames[index] == frame);
        ++index;
    }
}

Frame pack(const uint8_t* payload, uint16_t len)
{
    uint8_t output[FRAME_MAX_LEN];
    std::memset(output, 0, sizeof(output));
    const uint16_t frame_len = pack_frame(payload, len, output);
    CHECK(frame_len >= FRAME_MIN_LEN);
    return Frame(output, output + frame_len);
}

Frame packedCommand(uint8_t command)
{
    return pack(&command, 1);
}

void append(std::vector<uint8_t>& target, const Frame& bytes)
{
    target.insert(target.end(), bytes.begin(), bytes.end());
}

void test_pack_frame_golden_and_roundtrip()
{
    const Frame start = packedCommand(static_cast<uint8_t>('S'));
    const Frame expected_start = {0xAA, 0x55, 0x01, 0x53, 0x40, 0x1D, 0x0D};
    CHECK(start == expected_start);

    const Frame reset = packedCommand(static_cast<uint8_t>('N'));
    const Frame expected_reset = {0xAA, 0x55, 0x01, 0x4E, 0x80, 0x14, 0x0D};
    CHECK(reset == expected_reset);
    CHECK(FRAME_MAX_LEN == 519);

    uint8_t payload[255];
    CHECK(unpack_frame(expected_start.data(), static_cast<uint16_t>(expected_start.size()), payload) == 1);
    CHECK(payload[0] == 'S');
    CHECK(unpack_frame(expected_reset.data(), static_cast<uint16_t>(expected_reset.size()), payload) == 1);
    CHECK(payload[0] == 'N');

    const uint8_t lower_s = static_cast<uint8_t>('s');
    const uint8_t lower_n = static_cast<uint8_t>('n');
    CHECK(unpack_frame(packedCommand(lower_s).data(), 7, payload) == 1 && payload[0] == lower_s);
    CHECK(unpack_frame(packedCommand(lower_n).data(), 7, payload) == 1 && payload[0] == lower_n);

    Frame corrupt = expected_start;
    corrupt[4] ^= 0x01;
    CHECK(unpack_frame(corrupt.data(), static_cast<uint16_t>(corrupt.size()), payload) == UNPACK_ERR);

    // 复用现有转义/CRC：覆盖 AA、55、0D、1B 与普通字节的打包再解包。
    const uint8_t tricky[] = {0xAA, 0x55, 0x0D, 0x1B, 0x00, 0x7F};
    const Frame packed = pack(tricky, sizeof(tricky));
    const uint16_t len = unpack_frame(packed.data(), static_cast<uint16_t>(packed.size()), payload);
    CHECK(len == sizeof(tricky));
    CHECK(std::memcmp(payload, tricky, sizeof(tricky)) == 0);
}

void test_command_stream_fragmentation_noise_and_resync()
{
    const Frame start = packedCommand(static_cast<uint8_t>('S'));
    const Frame reset = packedCommand(static_cast<uint8_t>('N'));
    vision::CommandStream stream;
    std::vector<uint8_t> commands;

    // 逐字节喂入，前面有噪声和半个假帧头，测试跨分片保留 AA。
    const Frame noise = {0x00, 0xAA, 0x11, 0x55, 0xAA};
    for (uint8_t byte : noise) stream.feed(&byte, 1, commands);
    CHECK(commands.empty());
    for (uint8_t byte : start) stream.feed(&byte, 1, commands);
    CHECK(commands.size() == 1 && commands[0] == 'S');
    for (uint8_t byte : reset) stream.feed(&byte, 1, commands);
    CHECK(commands.size() == 2 && commands[1] == 'N');

    // 一次喂入多帧 + 前后垃圾。
    stream.reset();
    commands.clear();
    std::vector<uint8_t> batch = {0x12, 0x34, 0xAA};
    append(batch, start);
    append(batch, reset);
    batch.push_back(0xAA);
    batch.push_back(0x55);
    stream.feed(batch.data(), batch.size(), commands);
    CHECK(commands.size() == 2 && commands[0] == 'S' && commands[1] == 'N');
    // 尾部不完整 AA55 跨下一次喂入继续组成有效 N 帧。
    for (uint8_t byte : reset) stream.feed(&byte, 1, commands);
    CHECK(commands.size() == 3 && commands[2] == 'N');

    // 假 AA55 帧 + 错 CRC 的完整候选帧，都不能吞掉后面的有效命令。
    stream.reset();
    commands.clear();
    Frame corrupted = reset;
    corrupted[4] ^= 0x80;
    std::vector<uint8_t> hostile = {0xAA, 0x55, 0x00, 0x00, 0x0D};
    append(hostile, corrupted);
    append(hostile, start);
    stream.feed(hostile.data(), hostile.size(), commands);
    CHECK(commands.size() == 1 && commands[0] == 'S');

    // CRC 正确但业务载荷长度不是 1：整帧消费但不产生命令，后续帧照常解析。
    stream.reset();
    commands.clear();
    const uint8_t two_bytes[] = {'S', 'X'};
    const Frame long_payload = pack(two_bytes, 2);
    std::vector<uint8_t> mixed;
    append(mixed, long_payload);
    append(mixed, reset);
    stream.feed(mixed.data(), mixed.size(), commands);
    CHECK(commands.size() == 1 && commands[0] == 'N');
    stream.feed(nullptr, 0, commands); // 空输入不改变已有数据
    CHECK(commands.size() == 1);
}

void test_first_valid_digit_latches_only_after_successful_output()
{
    MockWriter writer;
    VisionController controller(writer);
    controller.start(1000);

    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(controller.digitSampleDue(1000));
    CHECK(!controller.digitSampleDue(999));
    CHECK(!controller.readyDue(1000));
    CHECK(!controller.poll(1000));
    CHECK(!controller.sampleLight(LightColor::GREEN));
    expectFrames(writer, {});

    CHECK(controller.sampleDigit(1000, PlateObservation()));
    expectFrames(writer, {UNKNOWN});
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(controller.nextDigitSampleMs() == 1100);

    // 未到 100 ms：不重复推理、不发帧。
    CHECK(!controller.sampleDigit(1001, valid("1", 1.0f)));
    expectFrames(writer, {UNKNOWN});

    // 低于 65%、其他标签、found=false 都只输出 UNKNOWN，不锁存。
    CHECK(controller.sampleDigit(1100, valid("1", 0.649f)));
    CHECK(controller.sampleDigit(1200, valid("4", 0.99f)));
    CHECK(controller.sampleDigit(1300, PlateObservation(false, "2", 1.0f)));
    expectFrames(writer, {UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN});
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(controller.nextReadyMs() == 0);

    // 恰为 65% 的数字 1：先实际写出 digit，再立即 READY 并锁存。
    CHECK(controller.sampleDigit(1400, valid("1", 0.65f)));
    expectFrames(writer, {UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN, D1, READY});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
    CHECK(controller.nextDigitSampleMs() == 1500);
    CHECK(controller.nextReadyMs() == 1600);
    CHECK(!controller.readyDue(1599));
    CHECK(controller.readyDue(1600));

    // 牌移开/低置信度/再变化都不撤销锁存，只影响当次数字帧。
    CHECK(controller.sampleDigit(1500, PlateObservation()));
    expectFrames(writer, {UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN, D1, READY, UNKNOWN});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
}

void test_write_failure_not_latch_and_ready_retry_cadence()
{
    MockWriter writer;
    VisionController controller(writer);
    controller.start(0);

    // 识别到有效 3，但第一次串口写失败：不算实际输出，保持等待。
    writer.failures_remaining = 1;
    CHECK(controller.sampleDigit(0, valid("3", 0.99f)));
    CHECK(writer.attempts == 1);
    expectFrames(writer, {});
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(controller.nextDigitSampleMs() == 100);
    CHECK(!controller.poll(0));
    expectFrames(writer, {});

    // 下个 100 ms 采样实际写成功，才锁存并立即 READY。
    CHECK(!controller.sampleDigit(99, valid("3", 0.99f)));
    CHECK(controller.sampleDigit(100, valid("3", 0.99f)));
    CHECK(writer.attempts == 3); // 失败的 digit + 成功的 digit + 首次 READY
    expectFrames(writer, {D3, READY});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
    CHECK(controller.nextReadyMs() == 300);

    // READY 写失败不会退回 WAIT；下一周期继续发。
    writer.clear();
    writer.failures_remaining = 1;
    CHECK(controller.poll(300)); // 到期并尝试；写失败只推进周期
    CHECK(writer.attempts == 1);
    expectFrames(writer, {});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
    CHECK(controller.nextReadyMs() == 500);
    CHECK(!controller.poll(499));
    CHECK(controller.poll(500));
    expectFrames(writer, {READY});
    CHECK(controller.nextReadyMs() == 700);
}

void test_digit_100ms_ready_200ms_no_auto_switch()
{
    MockWriter writer;
    VisionController controller(writer);
    controller.start(0);

    const PlateObservation two = valid("2", 0.9f);
    CHECK(controller.sampleDigit(0, two));
    expectFrames(writer, {D2, READY});
    writer.clear();

    // t=100..900：每 100 ms 一个数字；READY 只在 200 的倍数发出。
    for (uint64_t t = 100; t <= 900; t += 100) {
        controller.poll(t);
        CHECK(controller.sampleDigit(t, two));
    }
    expectFrames(writer, {D2, READY, D2, D2, READY, D2, D2, READY, D2, D2, READY, D2, D2});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);

    // t=1000：READY 与 UNKNOWN 都发；UNKNOWN 占采样但不影响 READY。
    CHECK(controller.poll(1000));
    CHECK(controller.sampleDigit(1000, valid("2", 0.6499f)));
    CHECK(writer.frames.size() == 15);
    CHECK(writer.frames[13] == READY);
    CHECK(writer.frames[14] == UNKNOWN);
    CHECK(controller.mode() == VisionMode::DIGIT_READY);

    // 不同数字直接逐帧输出，不需要连续确认；没有任何自动切 LIGHT/ACK。
    CHECK(controller.sampleDigit(1100, valid("3", 0.80f)));
    CHECK(controller.poll(1200));
    CHECK(controller.sampleDigit(1200, valid("1", 1.0f)));
    CHECK(writer.frames.size() == 18);
    CHECK(writer.frames[15] == D3);
    CHECK(writer.frames[16] == READY);
    CHECK(writer.frames[17] == D1);
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
    for (const Frame& frame : writer.frames) {
        CHECK(frame == READY || frame == D1 || frame == D2 || frame == D3 || frame == UNKNOWN);
        CHECK(frame != ACK);
    }

    // 连续 12 个有效采样后仍留在 DIGIT_READY，证明旧的“五次自动确认”已移除。
    uint64_t t = 1300;
    for (int i = 0; i < 12; ++i, t += 100) {
        controller.poll(t);
        CHECK(controller.sampleDigit(t, valid("2", 0.9f)));
        CHECK(controller.mode() == VisionMode::DIGIT_READY);
    }
}

void test_start_gate_idempotent_ack_and_raw_light()
{
    MockWriter writer;
    VisionController controller(writer);
    controller.start(0);

    // 未成功出过数字：START（含小写）一律忽略、不回 ACK。
    CHECK(!controller.handleCommand('S', 10));
    CHECK(!controller.handleCommand('s', 11));
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    expectFrames(writer, {});

    CHECK(controller.sampleDigit(0, valid("1", 0.9f)));
    expectFrames(writer, {D1, READY});
    CHECK(!controller.sampleLight(LightColor::RED));
    writer.clear();

    // 已锁存数字 -> START：只回 ACK，立即进入 LIGHT；无自动确认前奏。
    CHECK(controller.handleCommand('S', 50));
    CHECK(controller.mode() == VisionMode::LIGHT);
    expectFrames(writer, {ACK});

    // LIGHT 不再发 READY/数字，数字观察被忽略。
    CHECK(!controller.poll(200));
    CHECK(!controller.poll(1000));
    CHECK(!controller.sampleDigit(200, valid("2", 1.0f)));
    expectFrames(writer, {ACK});

    // 同一帧时刻连续调用也必须逐次原始输出；unknown 立即发且不污染后续。
    CHECK(controller.sampleLight(LightColor::RED));
    CHECK(controller.sampleLight(LightColor::RED));
    CHECK(controller.sampleLight(LightColor::YELLOW));
    CHECK(controller.sampleLight(LightColor::GREEN));
    CHECK(controller.sampleLight(LightColor::GREEN));
    CHECK(controller.sampleLight(LightColor::UNKNOWN));
    CHECK(controller.sampleLight(static_cast<LightColor>(99)));
    expectFrames(writer, {ACK, LIGHT_RED_OR_YELLOW, LIGHT_RED_OR_YELLOW, LIGHT_RED_OR_YELLOW,
                          LIGHT_GREEN, LIGHT_GREEN, UNKNOWN, UNKNOWN});
    CHECK(controller.mode() == VisionMode::LIGHT);

    // 灯色写失败必须如实返回 false；下一帧恢复后仍继续原始输出，不能停在失败态。
    writer.clear();
    writer.failures_remaining = 1;
    CHECK(!controller.sampleLight(LightColor::RED));
    expectFrames(writer, {});
    CHECK(controller.sampleLight(LightColor::GREEN));
    expectFrames(writer, {LIGHT_GREEN});

    // 重复 START / 小写 s：幂等，每次重新 ACK，仍保持 LIGHT。
    writer.clear();
    CHECK(controller.handleCommand('S', 100));
    CHECK(controller.handleCommand('s', 101));
    CHECK(controller.handleCommand('S', 102));
    expectFrames(writer, {ACK, ACK, ACK});
    CHECK(controller.mode() == VisionMode::LIGHT);

    // 旧调试模式命令不能退出/绕过新流程。
    writer.clear();
    CHECK(!controller.handleCommand('T', 110));
    CHECK(!controller.handleCommand('t', 111));
    CHECK(!controller.handleCommand('A', 112));
    CHECK(!controller.handleCommand('O', 113));
    CHECK(!controller.handleCommand('X', 114));
    CHECK(controller.mode() == VisionMode::LIGHT);
    expectFrames(writer, {});

    // 重复 START 的 ACK 之后，下一帧灯色仍逐帧输出。
    CHECK(controller.sampleLight(LightColor::GREEN));
    expectFrames(writer, {LIGHT_GREEN});
}

void test_reset_digits_from_any_state_clears_latch_and_timers()
{
    MockWriter writer;
    VisionController controller(writer);
    controller.start(0);
    CHECK(controller.sampleDigit(0, valid("1", 0.9f)));
    expectFrames(writer, {D1, READY});
    writer.clear();

    // DIGIT_READY --N--> WAIT：清 READY/锁存，旧 READY 到期点不再输出。
    CHECK(controller.handleCommand('N', 50));
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(controller.nextDigitSampleMs() == 50);
    CHECK(controller.nextReadyMs() == 0);
    CHECK(!controller.poll(200));
    CHECK(!controller.poll(400));
    expectFrames(writer, {RESET_ACK});

    // 复位后必须重新等到新的有效数字，才再次锁存并回 READY。
    CHECK(controller.sampleDigit(50, valid("2", 0.9f)));
    expectFrames(writer, {RESET_ACK, D2, READY});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
    writer.clear();

    // 进入 LIGHT 后旧调试 T/A/O 不会改变它，随后 N 从 LIGHT 拉回。
    CHECK(controller.handleCommand('S', 60));
    expectFrames(writer, {ACK});
    writer.clear();
    CHECK(controller.sampleLight(LightColor::GREEN));
    expectFrames(writer, {LIGHT_GREEN});
    writer.clear();

    // 在原 READY 到期点恰好复位：先解析命令再 poll，不能漏出旧 READY。
    CHECK(controller.handleCommand('n', 200));
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(!controller.poll(200));
    expectFrames(writer, {RESET_ACK});

    CHECK(controller.sampleDigit(200, PlateObservation()));
    expectFrames(writer, {RESET_ACK, UNKNOWN});
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(controller.sampleDigit(300, valid("3", 0.9f)));
    expectFrames(writer, {RESET_ACK, UNKNOWN, D3, READY});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);
    writer.clear();

    // READY 阶段收到小写 n 同样复位；回专用 RESET_ACK（'N'），不是 START_ACK。
    CHECK(controller.handleCommand('n', 350));
    expectFrames(writer, {RESET_ACK});
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);

    // WAIT 中重复 N 仍可立即进入数字采样；有效数字才再次锁存。
    writer.clear();
    CHECK(controller.handleCommand('N', 360));
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(!controller.poll(700));
    CHECK(controller.sampleDigit(400, valid("1", 0.7f)));
    expectFrames(writer, {RESET_ACK, D1, READY});
    CHECK(controller.mode() == VisionMode::DIGIT_READY);

    // WAIT 尚未出数字时再次复位仍是安全的，不会凭空 READY。
    writer.clear();
    CHECK(controller.handleCommand('N', 500));
    CHECK(controller.mode() == VisionMode::WAIT_FIRST_DIGIT);
    CHECK(!controller.poll(900));
    expectFrames(writer, {RESET_ACK});
}

void run(const char* name, void (*fn)())
{
    fn();
    ++g_tests;
    std::cout << "[PASS] " << name << std::endl;
}

} // namespace

int main()
{
    run("pack_frame golden + datapacking roundtrip", test_pack_frame_golden_and_roundtrip);
    run("command stream chunk/noise/resync", test_command_stream_fragmentation_noise_and_resync);
    run("first valid digit latch + recovery after write failure",
        test_first_valid_digit_latches_only_after_successful_output);
    run("write failure gate + READY retry cadence",
        test_write_failure_not_latch_and_ready_retry_cadence);
    run("100ms digit / 200ms READY / no auto switch",
        test_digit_100ms_ready_200ms_no_auto_switch);
    run("START gate + idempotent ACK + raw LIGHT",
        test_start_gate_idempotent_ack_and_raw_light);
    run("RESET_DIGITS from WAIT/READY/LIGHT", test_reset_digits_from_any_state_clears_latch_and_timers);
    std::cout << "All " << g_tests << " test groups passed (" << g_checks << " checks)." << std::endl;
    return 0;
}
