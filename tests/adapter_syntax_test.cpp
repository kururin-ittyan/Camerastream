// ESP32 DVP アダプタのホスト構文確認 (検証層①、実ドライバではない)
// モック esp_camera.h に対してコンパイル・実行し、行供給と
// fb 返却の意味論だけを確認する。
#include <stdio.h>
#include <string.h>

#define CAMERASTREAM_MOCK_ESP32 1
#include "../src/CamerastreamEsp32Dvp.h"
#include "../src/CamerastreamEspVideo.h"

static uint8_t g_pixels[4 * 2 * 2];  // 4x2 RGB565
static camera_fb_t g_fb;
static int g_return_count = 0;

extern "C" camera_fb_t *esp_camera_fb_get(void) { return &g_fb; }
extern "C" void esp_camera_fb_return(camera_fb_t *) { ++g_return_count; }

struct SumSink {
    int rows;
    uint32_t sum;
    SumSink() : rows(0), sum(0) {}
    bool on_row(uint16_t, const uint8_t *row,
                const camerastream::FrameDesc &desc) {
        ++rows;
        for (uint32_t i = 0; i < desc.row_bytes(); ++i) sum += row[i];
        return true;
    }
};

int main() {
    for (int i = 0; i < 16; ++i) g_pixels[i] = static_cast<uint8_t>(i);
    g_fb.buf = g_pixels;
    g_fb.len = sizeof(g_pixels);
    g_fb.width = 4;
    g_fb.height = 2;
    g_fb.format = PIXFORMAT_RGB565;

    camerastream::Esp32DvpCapture capture;
    camerastream::Camera<camerastream::Esp32DvpCapture> cam(capture);
    uint8_t row_buf[8];
    SumSink sink;
    camerastream::FrameDesc desc;
    if (!cam.capture_to(sink, row_buf, sizeof(row_buf), &desc)) {
        printf("capture failed\n");
        return 1;
    }
    if (sink.rows != 2 || desc.width != 4 || desc.height != 2 ||
        desc.format != camerastream::PixelFormat::Rgb565 ||
        g_return_count != 1) {
        printf("unexpected: rows=%d return=%d\n", sink.rows, g_return_count);
        return 1;
    }
    uint32_t expect = 0;
    for (int i = 0; i < 16; ++i) expect += i;
    if (sink.sum != expect) {
        printf("sum mismatch\n");
        return 1;
    }
    // --- ESP_Video アダプタ (P4 CSI 経路) ---
    // stride にパディングのある RGB565 4x2 (行ピッチ 12B、実データ 8B)
    static uint8_t v_pixels[24];
    for (int i = 0; i < 24; ++i) v_pixels[i] = static_cast<uint8_t>(i);
    ESPVideoCaptureDevClass dev;
    dev.set_mock_frame(v_pixels, sizeof(v_pixels), 4, 2,
                       ESP_VIDEO_FORMAT_RGB565);
    camerastream::EspVideoCapture vcapture(dev);
    camerastream::Camera<camerastream::EspVideoCapture> vcam(vcapture);
    SumSink vsink;
    if (!vcam.capture_to(vsink, row_buf, sizeof(row_buf), &desc)) {
        printf("esp_video capture failed\n");
        return 1;
    }
    // 行データは各行先頭 8B のみ (パディング 8..11 / 20..23 は含まない)
    uint32_t v_expect = 0;
    for (int i = 0; i < 8; ++i) v_expect += i;
    for (int i = 12; i < 20; ++i) v_expect += i;
    if (vsink.rows != 2 || vsink.sum != v_expect ||
        desc.format != camerastream::PixelFormat::Rgb565 ||
        dev.end_count() != 1) {
        printf("esp_video unexpected: rows=%d sum=%u end=%d\n",
               vsink.rows, vsink.sum, dev.end_count());
        return 1;
    }
    // RAW10 は未対応として begin_frame で弾く (バッファは返却される)
    dev.set_mock_frame(v_pixels, sizeof(v_pixels), 4, 2,
                       ESP_VIDEO_FORMAT_RAW10);
    camerastream::FrameDesc rdesc;
    if (vcapture.begin_frame(rdesc) || dev.end_count() != 2) {
        printf("esp_video raw10 not rejected\n");
        return 1;
    }
    // JPEG 素通し (1チャンク)
    dev.set_mock_frame(v_pixels, 10, 320, 240, ESP_VIDEO_FORMAT_JPEG);
    if (!vcapture.begin_frame(rdesc) || rdesc.height != 1 ||
        vcapture.jpeg_len() != 10) {
        printf("esp_video jpeg unexpected\n");
        return 1;
    }
    uint8_t chunk[16];
    if (!vcapture.read_row(0, chunk, sizeof(chunk)) ||
        memcmp(chunk, v_pixels, 10) != 0) {
        printf("esp_video jpeg read failed\n");
        return 1;
    }
    vcapture.end_frame();
    if (dev.end_count() != 3) {
        printf("esp_video jpeg end count\n");
        return 1;
    }


    // --- 公開前監査の回帰 (2026-12-22) ---
    // Dvp: stride パディング付き fb を受け、行データのみ写す
    {
        static uint8_t padded[24];
        for (int i = 0; i < 24; ++i) padded[i] = static_cast<uint8_t>(i);
        g_fb.buf = padded; g_fb.len = 24; g_fb.width = 4;
        g_fb.height = 2; g_fb.format = PIXFORMAT_RGB565;
        camerastream::Esp32DvpCapture cap;
        camerastream::FrameDesc d;
        if (!cap.begin_frame(d)) { printf("dvp padded rejected\n"); return 1; }
        uint8_t row[8];
        if (!cap.read_row(1, row, sizeof(row)) || row[0] != 12 ||
            row[7] != 19) { printf("dvp padded row wrong\n"); return 1; }
        cap.end_frame();
        // 短い fb / null buf / JPEG len=0 は返却して失敗
        const int rc = g_return_count;
        g_fb.len = 8;
        if (cap.begin_frame(d) || g_return_count != rc + 1) {
            printf("dvp short fb not rejected\n"); return 1;
        }
        g_fb.len = 16; g_fb.buf = 0;
        if (cap.begin_frame(d) || g_return_count != rc + 2) {
            printf("dvp null buf not rejected\n"); return 1;
        }
        g_fb.buf = padded; g_fb.format = PIXFORMAT_JPEG; g_fb.len = 0;
        if (cap.begin_frame(d) || g_return_count != rc + 3) {
            printf("dvp jpeg len0 not rejected\n"); return 1;
        }
        // 割り切れない len (4x2 RGB565 で 21B。stride 推定がずれる)
        // は fb を返却して失敗 (Issue #1 回帰。EspVideo 側と同一契約)
        g_fb.buf = padded; g_fb.format = PIXFORMAT_RGB565; g_fb.len = 21;
        if (cap.begin_frame(d) || g_return_count != rc + 4) {
            printf("dvp indivisible len accepted\n"); return 1;
        }
        // 回復可能 (保持していない)
        g_fb.format = PIXFORMAT_RGB565; g_fb.len = 16;
        g_fb.buf = g_pixels;
        if (!cap.begin_frame(d)) { printf("dvp recover failed\n"); return 1; }
        cap.end_frame();
    }
    // EspVideo: JPEG size=0 拒否、割り切れない size 拒否、短い len 拒否
    {
        const int ec = dev.end_count();
        camerastream::FrameDesc d;
        dev.set_mock_frame(v_pixels, 0, 320, 240, ESP_VIDEO_FORMAT_JPEG);
        if (vcapture.begin_frame(d) || dev.end_count() != ec + 1) {
            printf("esp_video jpeg size0 not rejected\n"); return 1;
        }
        dev.set_mock_frame(v_pixels, 20, 4, 2, ESP_VIDEO_FORMAT_RGB565);
        // 20 は height=2 で割り切れる (stride=10) ので受け付ける
        if (!vcapture.begin_frame(d)) {
            printf("esp_video stride10 rejected\n"); return 1;
        }
        uint8_t row[8];
        if (vcapture.read_row(0, row, 4)) {
            printf("esp_video short len accepted\n"); return 1;
        }
        vcapture.end_frame();
        dev.set_mock_frame(v_pixels, 21, 4, 2, ESP_VIDEO_FORMAT_RGB565);
        if (vcapture.begin_frame(d)) {
            printf("esp_video indivisible size accepted\n"); return 1;
        }
    }

    // Issue #4 回帰: 前フレーム保持中の begin_frame は
    // 前フレームを解放して失敗する (失敗時は解放済み契約)
    {
        camerastream::Esp32DvpCapture cap;
        camerastream::FrameDesc d;
        g_fb.buf = g_pixels; g_fb.len = 16; g_fb.width = 4;
        g_fb.height = 2; g_fb.format = PIXFORMAT_RGB565;
        if (!cap.begin_frame(d)) {
            printf("dvp hold begin failed\n"); return 1;
        }
        const int rc = g_return_count;
        if (cap.begin_frame(d) || g_return_count != rc + 1) {
            printf("dvp held frame not released on failure\n");
            return 1;
        }
        uint8_t row[8];
        if (cap.read_row(0, row, sizeof(row))) {
            printf("dvp read after release accepted\n"); return 1;
        }
        if (!cap.begin_frame(d)) {  // 再試行で次フレームが取れる
            printf("dvp re-begin failed\n"); return 1;
        }
        cap.end_frame();
    }
    {
        camerastream::FrameDesc d;
        dev.set_mock_frame(v_pixels, sizeof(v_pixels), 4, 2,
                           ESP_VIDEO_FORMAT_RGB565);
        if (!vcapture.begin_frame(d)) {
            printf("esp_video hold begin failed\n"); return 1;
        }
        const int ec = dev.end_count();
        if (vcapture.begin_frame(d) || dev.end_count() != ec + 1) {
            printf("esp_video held frame not released on failure\n");
            return 1;
        }
        uint8_t row[8];
        if (vcapture.read_row(0, row, sizeof(row))) {
            printf("esp_video read after release accepted\n");
            return 1;
        }
        if (!vcapture.begin_frame(d)) {
            printf("esp_video re-begin failed\n"); return 1;
        }
        vcapture.end_frame();
    }

    printf("adapter syntax test ok\n");
    return 0;
}
