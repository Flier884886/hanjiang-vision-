// ============================================================
// main.cpp - MaixCAM 视觉主程序（协议/状态逻辑在 vision_logic.*）
//
// 开机顺序：
//   1. UART3 打开成功、摄像头/固定曝光配置成功、数字模型实际加载成功；
//   2. 进入等待首个高置信度数字 1/2/3；此时不响应 START；
//   3. 首次有效数字真的写进串口后锁存 DIGIT_READY，之后一直做数字识别：
//      每 100 ms 发数字或 UNKNOWN，约每 200 ms 发 READY；
//   4. 收到电控的 CMD_START('S') 才切到 LIGHT，回 START_ACK；
//      此后每处理一帧立即发红/黄('e')、绿('r')或 UNKNOWN，不自动切模式；
//   5. CMD_RESET_DIGITS('N') 从任意状态回到第 2 步重新初始化数字。
//
// 数字/灯色识别算法分别在 number_plate.cpp / traffic_light.cpp，本文件只负责
// 硬件适配、调用算法和转发状态机产生的四字节帧；不控制任何 LED/灯带。
// ============================================================

#define DISABLE_DEBUG_LOG 0

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "maix_camera.hpp"
#include "maix_err.hpp"
#include "maix_image.hpp"
#include "maix_image_cv.hpp"
#include "maix_pinmap.hpp"
#include "maix_time.hpp"
#include "maix_uart.hpp"

#include "datapacking.hpp"
#include "number_plate.hpp"
#include "traffic_light.hpp"
#include "vision_logic.hpp"

static_assert(static_cast<uint8_t>(LightState::Red) ==
                  static_cast<uint8_t>(vision::LightColor::RED),
              "traffic_light.hpp 与 vision_logic.hpp 的红灯编号必须一致");
static_assert(static_cast<uint8_t>(LightState::Green) ==
                  static_cast<uint8_t>(vision::LightColor::GREEN),
              "traffic_light.hpp 与 vision_logic.hpp 的绿灯编号必须一致");
static_assert(static_cast<uint8_t>(LightState::Yellow) ==
                  static_cast<uint8_t>(vision::LightColor::YELLOW),
              "traffic_light.hpp 与 vision_logic.hpp 的黄灯编号必须一致");
static_assert(static_cast<uint8_t>(LightState::Unknown) ==
                  static_cast<uint8_t>(vision::LightColor::UNKNOWN),
              "traffic_light.hpp 与 vision_logic.hpp 的未知灯色编号必须一致");

// 【DEBUG】写日志辅助函数（串口发送不写这里，避免影响节奏）
static void debugLog(const char* fmt, ...)
{
#if DISABLE_DEBUG_LOG == 0
    FILE* f = fopen("/tmp/vision_new_boot.log", "a");
    if (!f) return;
    va_list args;
    va_start(args, fmt);
    vfprintf(f, fmt, args);
    va_end(args);
    fprintf(f, "\n");
    fclose(f);
#endif
}

class UartFrameWriter : public vision::FrameWriter {
public:
    explicit UartFrameWriter(maix::peripheral::uart::UART* uart) : uart_(uart) {}

    bool writeFrame(const uint8_t* data, size_t len) override
    {
        if (!uart_ || !data || len == 0 || !uart_->is_open()) return false;
        // MaixCDK write 返回实际成功字节数；有界续写，不能把一次短写当整帧成功。
        size_t sent = 0;
        while (sent < len) {
            const int n = uart_->write(data + sent, static_cast<int>(len - sent));
            if (n <= 0) return false;
            sent += static_cast<size_t>(n);
        }
        return true;
    }

private:
    maix::peripheral::uart::UART* uart_;
};

static maix::peripheral::uart::UART* openUart()
{
    const char* const candidates[] = {"/dev/ttyS3", "/dev/ttyS2"};
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        maix::peripheral::uart::UART* uart = nullptr;
        try {
            uart = new maix::peripheral::uart::UART(candidates[i], 115200);
            if (uart && uart->is_open()) {
                debugLog("uart %s open ok", candidates[i]);
                return uart;
            }
            if (uart) debugLog("uart %s opened but is_open() is false", candidates[i]);
        } catch (const std::exception& e) {
            debugLog("uart %s open failed: %s", candidates[i], e.what());
        }
        delete uart;
    }
    return nullptr;
}

// 把 MaixCDK Image 转成 BGR 的 cv::Mat
static cv::Mat maixImageToBgrMat(maix::image::Image& img)
{
    cv::Mat mat;
    if (maix::image::image2cv(img, mat, true, true) != maix::err::ERR_NONE) {
        return cv::Mat();
    }
    return mat;
}

static vision::LightColor toVisionLight(LightState light)
{
    switch (light) {
    case LightState::Red:    return vision::LightColor::RED;
    case LightState::Green:  return vision::LightColor::GREEN;
    case LightState::Yellow: return vision::LightColor::YELLOW;
    case LightState::Unknown:
    default:                 return vision::LightColor::UNKNOWN;
    }
}

int main()
{
#if DISABLE_DEBUG_LOG == 0
    remove("/tmp/vision_new_boot.log");
#endif
    debugLog("program started");

    // 初始化任何一步失败都退出，不进入主循环、不发 READY/数字/ACK。
    const auto failInit = [](const char* reason) -> int {
        debugLog("INIT FAILED: %s", reason);
        return -1;
    };

    // ========== 1. 配置 UART3 引脚 ==========
    const maix::err::Err pin_err_tx =
        maix::peripheral::pinmap::set_pin_function("P19", "UART3_TX");
    if (pin_err_tx != maix::err::ERR_NONE) {
        debugLog("pin P19 -> UART3_TX FAILED, err code: %d", (int)pin_err_tx);
        return failInit("pinmap TX");
    }
    const maix::err::Err pin_err_rx =
        maix::peripheral::pinmap::set_pin_function("P20", "UART3_RX");
    if (pin_err_rx != maix::err::ERR_NONE) {
        debugLog("pin P20 -> UART3_RX FAILED, err code: %d", (int)pin_err_rx);
        return failInit("pinmap RX");
    }
    debugLog("pinmap done");

    // ========== 2. 尝试打开串口，两个候选都失败必须退出 ==========
    std::unique_ptr<maix::peripheral::uart::UART> uart(openUart());
    if (!uart) return failInit("UART3/UART2 open failed");

    // ========== 3. 打开相机并核对固定曝光确实生效 ==========
    maix::camera::Camera cam(640, 480, maix::image::Format::FMT_RGB888);
    if (!cam.is_opened()) return failInit("camera open failed");
    if (cam.set_fps(30.0) != maix::err::ERR_NONE) return failInit("camera set_fps(30) failed");
    debugLog("camera open ok");

    const maix::camera::AeMode ae_set = cam.exp_mode(maix::camera::AeMode::Manual);
    const int iso_set = cam.iso(100);
    const int exposure_set = cam.exposure(800);
    maix::time::sleep_ms(500); // 参数需数帧后才生效，等待后回读确认
    const maix::camera::AeMode ae_read = cam.exp_mode();
    const int iso_read = cam.iso();
    const int exposure_read = cam.exposure();
    debugLog("exposure set returns: mode=%s iso=%d exposure=%dus; readback: mode=%s iso=%d exposure=%dus",
             ae_set == maix::camera::AeMode::Manual ? "manual" : "other",
             iso_set, exposure_set,
             ae_read == maix::camera::AeMode::Manual ? "manual" : "other",
             iso_read, exposure_read);
    if (ae_set != maix::camera::AeMode::Manual || iso_set != 100 || exposure_set != 800 ||
        ae_read != maix::camera::AeMode::Manual || iso_read != 100 || exposure_read != 800) {
        return failInit("camera fixed exposure readback mismatch (need manual/ISO100/800us)");
    }

    // ========== 4. 数字模型必须在进入主循环前实际加载成功 ==========
    if (!initNumberPlate()) return failInit("number plate model load failed");
    debugLog("number plate init ok");

    // ========== 5. 运行状态机 ==========
    UartFrameWriter writer(uart.get());
    vision::VisionController controller(writer);
    vision::CommandStream command_stream;
    controller.start(maix::time::ticks_ms());
    debugLog("init complete: uart+camera+exposure+model; wait first valid digit");

    std::vector<uint8_t> commands;

    // 读空当前串口缓存 -> 解帧 -> 依次交状态机 -> 驱动 READY。
    const auto serviceInput = [&](uint64_t now_ms) {
        commands.clear();
        if (uart && uart->is_open()) {
            // 短命令每帧 7 字节；一轮最多读 256 字节，兼容多次重发的 START。
            for (int i = 0; i < 256; ++i) {
                maix::Bytes* data = uart->read(1, 0);
                if (!data) break;
                if (data->size() == 0) {
                    delete data;
                    break;
                }
                const uint8_t byte = static_cast<uint8_t>((*data)[0]);
                delete data;
                command_stream.feed(&byte, 1, commands);
            }
        }

        for (size_t i = 0; i < commands.size(); ++i) {
            const uint8_t cmd = commands[i];
            const vision::VisionMode before = controller.mode();
            const bool accepted = controller.handleCommand(cmd, now_ms);
            const vision::VisionMode after = controller.mode();
            if (accepted || before != after) {
                debugLog("command 0x%02X accepted=%d mode %d -> %d",
                         static_cast<unsigned>(cmd), accepted ? 1 : 0,
                         static_cast<int>(before), static_cast<int>(after));
            }
        }

        controller.poll(now_ms); // 仅 DIGIT_READY 阶段约每 200 ms 发 READY
    };

    while (true) {
        uint64_t now_ms = maix::time::ticks_ms();
        serviceInput(now_ms);

        maix::image::Image* img = cam.read();
        now_ms = maix::time::ticks_ms();
        serviceInput(now_ms); // cam.read() 等待期间到达的命令也及时处理
        now_ms = maix::time::ticks_ms();

        if (controller.mode() == vision::VisionMode::LIGHT) {
            // LIGHT：每一帧立即给原始结果
            if (!img) {
                maix::time::sleep_ms(1);
                continue;
            }
            vision::LightColor color = vision::LightColor::UNKNOWN;
            try {
                const cv::Mat bgr = maixImageToBgrMat(*img);
                if (!bgr.empty()) {
                    color = toVisionLight(processTrafficLight(bgr));
                }
            } catch (const std::exception& e) {
                debugLog("traffic light exception: %s", e.what());
            } catch (...) {
                debugLog("traffic light unknown exception");
            }
            delete img;
            controller.sampleLight(color);
            continue;
        }

        // DIGIT_WAIT / DIGIT_READY：只有到达采样时刻才跑数字推理并出一帧。
        if (!controller.digitSampleDue(now_ms)) {
            if (img) delete img;
            else maix::time::sleep_ms(1);
            continue;
        }

        vision::PlateObservation observation; // 默认 found=false -> UNKNOWN
        if (img) {
            try {
                const cv::Mat bgr = maixImageToBgrMat(*img);
                if (!bgr.empty()) {
                    const PlateResult plate = processNumberPlate(bgr);
                    observation.found = plate.found;
                    observation.text = plate.text;
                    observation.confidence = plate.confidence;
                }
            } catch (const std::exception& e) {
                debugLog("number plate exception: %s", e.what());
            } catch (...) {
                debugLog("number plate unknown exception");
            }
            delete img;
        }
      
        const uint64_t done_ms = maix::time::ticks_ms();
        controller.sampleDigit(done_ms, observation);
    }

    return 0;
}
