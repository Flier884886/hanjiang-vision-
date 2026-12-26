#include <cstdio>
#include <cstdint>
#include <vector>
#include "traffic_light.hpp"

static unsigned checks;
static unsigned failures;
#define CHECK(cond) do { \
    checks++; \
    if (!(cond)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

struct Frame {
    int w; int h; size_t stride; std::vector<uint8_t> bytes;
    Frame(int width, int height, size_t extraStride = 0)
        : w(width), h(height), stride(static_cast<size_t>(width) * 3u + extraStride),
          bytes(stride * static_cast<size_t>(height), 0u) {}
    void pixel(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
        uint8_t* p = bytes.data() + static_cast<size_t>(y) * stride + static_cast<size_t>(x) * 3u;
        p[0] = b; p[1] = g; p[2] = r;
    }
    void fill(uint8_t r, uint8_t g, uint8_t b) {
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) pixel(x, y, r, g, b);
    }
    void disk(int cx, int cy, int radius, uint8_t r, uint8_t g, uint8_t b) {
        const int rr = radius * radius;
        for (int y = cy - radius; y <= cy + radius; y++) {
            if (y < 0 || y >= h) continue;
            for (int x = cx - radius; x <= cx + radius; x++) {
                if (x < 0 || x >= w) continue;
                const int dx = x - cx, dy = y - cy;
                if (dx * dx + dy * dy <= rr) pixel(x, y, r, g, b);
            }
        }
    }
    void rect(int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b) {
        for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) pixel(x, y, r, g, b);
    }
    cv::Mat mat() { cv::Mat m; m.data = bytes.data(); m.cols = w; m.rows = h; m.step = stride; return m; }
};

static LightState classify(Frame& f) { cv::Mat m = f.mat(); return processTrafficLight(m); }

static void lamp_cases(void)
{
    struct Case { const char* name; uint8_t r, g, b; uint8_t br, bg, bb; LightState expect; };
    const Case cases[] = {
        {"red dim",             106,   0,  12,  22,  23,  28, LightState::Red},
        {"red normal",          230,  25,  25,  60,  64,  72, LightState::Red},
        {"red orange",          255,  90,  20,  80,  85,  95, LightState::Red},
        {"red washed",          255, 120, 105, 150, 155, 165, LightState::Red},
        {"red bright clipped",  255,  70,  60, 180, 185, 190, LightState::Red},
        {"yellow warm",         240, 210,  25,  90,  95, 105, LightState::Red},
        {"yellow amber",        255, 180,  20, 160, 165, 170, LightState::Red},
        {"green dim",             0, 110,  25,  30,  33,  40, LightState::Green},
        {"green normal",         20, 220,  60,  70,  80,  90, LightState::Green},
        {"green mint",           70, 230, 130, 140, 150, 160, LightState::Green},
        {"gray no-light",       150, 150, 150, 145, 150, 155, LightState::Unknown},
    };
    for (const Case& c : cases) {
        Frame f(640, 480);
        f.fill(c.br, c.bg, c.bb);
        f.disk(375, 226, 35, c.r, c.g, c.b);
        const LightState got = classify(f);
        if (got != c.expect) printf("  %s -> %d\n", c.name, static_cast<int>(got));
        CHECK(got == c.expect);
    }
}

static void background_and_color_suppression(void)
{
    Frame solid(640, 480);
    solid.fill(140, 95, 70); CHECK(classify(solid) == LightState::Unknown);   // wood whole frame
    solid.fill(20, 130, 40); CHECK(classify(solid) == LightState::Unknown);   // green whole frame
    solid.fill(128, 128, 128); CHECK(classify(solid) == LightState::Unknown);

    Frame slab(640, 480);
    slab.fill(90, 90, 90);
    slab.rect(80, 80, 500, 400, 140, 95, 70);
    CHECK(classify(slab) == LightState::Unknown);                             // too large to be lamp
    slab.fill(90, 90, 90);
    slab.rect(80, 80, 500, 400, 20, 130, 40);
    CHECK(classify(slab) == LightState::Unknown);

    Frame red_on_green(640, 480);
    red_on_green.fill(25, 135, 45);
    red_on_green.disk(300, 220, 32, 240, 35, 30);
    CHECK(classify(red_on_green) == LightState::Red);

    Frame green_on_warm(640, 480);
    green_on_warm.fill(150, 105, 75);
    green_on_warm.disk(300, 220, 32, 20, 220, 60);
    CHECK(classify(green_on_warm) == LightState::Green);

    Frame yellow_on_green(640, 480);
    yellow_on_green.fill(30, 130, 40);
    yellow_on_green.disk(300, 220, 32, 240, 205, 25);
    CHECK(classify(yellow_on_green) == LightState::Red);
}

static void size_edges_stride_and_empty(void)
{
    for (int radius : {10, 15, 24, 35, 50, 70, 90}) {
        Frame f(640, 480);
        f.fill(70, 75, 85);
        f.disk(375, 226, radius, 240, 35, 30);
        CHECK(classify(f) == LightState::Red);
    }
    // Extra row padding proves rows use step rather than assuming tightly packed width*3.
    Frame padded(640, 480, 64u);
    padded.fill(55, 60, 70);
    padded.disk(320, 240, 38, 235, 45, 30);
    CHECK(classify(padded) == LightState::Red);

    // Non-integer scale ratios must stay in bounds and still detect a central disk.
    Frame odd(641, 479);
    odd.fill(40, 45, 55);
    odd.disk(320, 240, 36, 20, 220, 60);
    CHECK(classify(odd) == LightState::Green);

    cv::Mat empty;
    CHECK(processTrafficLight(empty) == LightState::Unknown);
    Frame tiny(3, 3); tiny.fill(255, 0, 0);
    CHECK(classify(tiny) == LightState::Unknown);
    cv::Mat wrong = padded.mat(); wrong.type_code = 0;
    CHECK(processTrafficLight(wrong) == LightState::Unknown);
}

int main(void)
{
    lamp_cases();
    background_and_color_suppression();
    size_edges_stride_and_empty();
    if (failures) { printf("FAILED %u/%u checks\n", failures, checks); return 1; }
    printf("PASS %u checks\n", checks);
    return 0;
}
