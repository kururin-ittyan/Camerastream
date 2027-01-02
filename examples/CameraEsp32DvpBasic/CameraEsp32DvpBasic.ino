// Camerastream ESP32 DVP 基本スケッチ (XIAO ESP32-S3 Sense 向け)
// Version 0.5.2
//
// 対象: Seeed Studio XIAO ESP32-S3 Sense (OV2640 同梱、PSRAM 有効化必須)。
// esp32-camera で QVGA RGB565 を取得し、Camerastream の行ストリームで
// ROI 平均輝度・ヒストグラムを出す。フレーム全体は PSRAM 上の
// esp32-camera フレームバッファにあり、Camerastream 側は行単位で処理する。
//
// ピン配置の出典: Seeed Studio Wiki
//   "Camera Usage for Sense Version" (カメラスロット占有 GPIO 表)
//   https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/
//   PWDN / RESET はカメラスロットの 14 GPIO に含まれず、Seeed 公式
//   サンプルでも -1 (未接続) とされている。
//   https://wiki.seeedstudio.com/tinyml_course_Image_classification_project/
//
// ビルド例 (リポジトリルートから。PSRAM は OPI を選択):
//   arduino-cli compile --fqbn "esp32:esp32:XIAO_ESP32S3:PSRAM=opi"
//     --library "$PWD" examples/CameraEsp32DvpBasic
//
// 検証範囲: ESP32 core 4.0.0 で実コンパイル確認済み。実機未実施。
// MIPI CSI-2 (ESP32-P4) は対象外 (esp-video / esp_cam_sensor 前提、
// docs/FEASIBILITY.md 参照)。
#include "Camerastream.h"
#include "CamerastreamEsp32Dvp.h"

using namespace camerastream;

// XIAO ESP32-S3 Sense カメラピン (出典は冒頭コメント)
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    10
#define CAM_PIN_SIOD    40  // SCCB SDA (CAM_SDA)
#define CAM_PIN_SIOC    39  // SCCB SCL (CAM_SCL)
#define CAM_PIN_Y9      48  // DVP_Y9 (pin_d7)
#define CAM_PIN_Y8      11  // DVP_Y8 (pin_d6)
#define CAM_PIN_Y7      12  // DVP_Y7 (pin_d5)
#define CAM_PIN_Y6      14  // DVP_Y6 (pin_d4)
#define CAM_PIN_Y5      16  // DVP_Y5 (pin_d3)
#define CAM_PIN_Y4      18  // DVP_Y4 (pin_d2)
#define CAM_PIN_Y3      17  // DVP_Y3 (pin_d1)
#define CAM_PIN_Y2      15  // DVP_Y2 (pin_d0)
#define CAM_PIN_VSYNC   38
#define CAM_PIN_HREF    47
#define CAM_PIN_PCLK    13

static Esp32DvpCapture capture;
static Camera<Esp32DvpCapture> camera(capture);
// QVGA RGB565 の1行分。解像度を上げる場合は行バッファも広げる。
static uint8_t row_buf[320 * 2];
static uint8_t gray_buf[320];
static bool camera_ready = false;

static bool init_camera() {
    camera_config_t config = {};
    config.pin_pwdn     = CAM_PIN_PWDN;
    config.pin_reset    = CAM_PIN_RESET;
    config.pin_xclk     = CAM_PIN_XCLK;
    config.pin_sccb_sda = CAM_PIN_SIOD;
    config.pin_sccb_scl = CAM_PIN_SIOC;
    config.pin_d7       = CAM_PIN_Y9;
    config.pin_d6       = CAM_PIN_Y8;
    config.pin_d5       = CAM_PIN_Y7;
    config.pin_d4       = CAM_PIN_Y6;
    config.pin_d3       = CAM_PIN_Y5;
    config.pin_d2       = CAM_PIN_Y4;
    config.pin_d1       = CAM_PIN_Y3;
    config.pin_d0       = CAM_PIN_Y2;
    config.pin_vsync    = CAM_PIN_VSYNC;
    config.pin_href     = CAM_PIN_HREF;
    config.pin_pclk     = CAM_PIN_PCLK;
    config.xclk_freq_hz = 20000000;
    config.ledc_timer   = LEDC_TIMER_0;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.pixel_format = PIXFORMAT_RGB565;
    config.frame_size   = FRAMESIZE_QVGA;  // 320x240
    config.jpeg_quality = 12;  // RGB565 では未使用
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    return esp_camera_init(&config) == ESP_OK;
}

void setup() {
    Serial.begin(115200);
    camera_ready = init_camera();
    if (!camera_ready) {
        Serial.println("esp_camera_init failed");
    }
}

void loop() {
    if (!camera_ready) {
        delay(1000);
        return;
    }
    RoiStatsSink sink(Roi(0, 0, 320, 240), 4, gray_buf, sizeof(gray_buf));
    FrameDesc desc;
    if (!camera.capture_to(sink, row_buf, sizeof(row_buf), &desc)) {
        Serial.print("capture failed, error=");
        Serial.println(static_cast<int>(camera.last_error()));
        camera.clear();
        delay(1000);
        return;
    }
    Serial.print("mean=");
    Serial.print(sink.stats.mean());
    Serial.print(" count=");
    Serial.println(sink.stats.count);
    delay(100);
}
