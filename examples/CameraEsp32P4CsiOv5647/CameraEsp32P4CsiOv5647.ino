// Camerastream ESP32-P4 MIPI CSI-2 基本スケッチ (OV5647 向け)
// Version 0.5.2
//
// 対象: ESP32-P4 ボード (15ピン 1.0mm CSI FFC コネクタ付き) +
// Raspberry Pi Camera v1 (OV5647) 等の MIPI CSI-2 2lane モジュール。
// arduino-esp32 コア同梱の公式 ESP_Video ライブラリで
// esp_video / esp_cam_sensor / ISP を初期化し、ISP 変換後の
// RGB565 フレームを Camerastream の行ストリームで統計処理する。
// フレーム全体は PSRAM 上のドライババッファにあり、
// Camerastream 側は行バッファと固定長統計だけを持つ。
//
// 分担: センサー初期化 (SCCB レジスタ表) は esp_cam_sensor の
// OV5647 ドライバが行う。CamerastreamOv5647Modes.h の表を
// 同じセンサーへ二重適用しないこと (SCCB 競合)。
// 詳細・配線・ケーブル向き・XCLK 25MHz/24MHz 問題は
// docs/RPI_OV5647_ARDUINO.md を必ず読むこと。
//
// 前提:
// - ESP32 core 4.0.0 (ESP_Video 同梱、P4 向け prebuilt libs で
//   CONFIG_CAMERA_OV5647 / MIPI CSI デバイス有効を確認済み)。
//   ESP_Video 自体は core 3.3.11 以降に同梱。
// - PSRAM 有効化が事実上必須。
// - SCCB ピンは ESP32-P4-Function-EV-Board V1.5 の公式例に合わせ
//   SDA=GPIO7 / SCL=GPIO8。ボードにより異なるので要確認。
// - ESP32-P4-Function-EV-Board では RPi カメラ用に
//   接点面が逆の FFC ケーブルが要る (BSP 例の注記。docs/RPI_OV5647_ARDUINO.md 参照)。
//
// ビルド例 (リポジトリルートから):
//   arduino-cli compile --fqbn "esp32:esp32:esp32p4:PSRAM=enabled"
//     --library "$PWD" examples/CameraEsp32P4CsiOv5647
// ChipVariant (P4 リビジョン) は実ボードに合わせて選択すること。
//
// 検証範囲: ESP32 core 4.0.0 / esp32p4 で実コンパイル確認済み
// (構文・リンクまで)。実機未実施。
// 公開リポジトリの CI 対象 (開発リポジトリの CI では対象外。
// ボード定義は esp32p4 汎用 + PSRAM 有効で固定している)。
#include <ESP_Video.h>

#include "Camerastream.h"
#include "CamerastreamEspVideo.h"

#if !defined(CONFIG_IDF_TARGET_ESP32P4)
#error "This example is for ESP32-P4 (MIPI CSI-2)"
#endif

using namespace camerastream;

// SCCB (ESP32-P4-Function-EV-Board V1.5 公式例の配線)
#define CAM_SCCB_I2C_PORT 0
#define CAM_SCCB_SCL_PIN  8
#define CAM_SCCB_SDA_PIN  7
// CAM_IO0 (FFC pin 11、モジュール電源イネーブル) をボードが
// GPIO で駆動する構成なら、その GPIO 番号をここに入れる。
// ボード側で 3.3V に固定されている構成では -1 のまま。
// どちらかはボード回路図で要確認 (docs/RPI_OV5647_ARDUINO.md)。
#define CAM_IO0_PIN       -1

static ESPVideoClass video;
static ESPVideoCaptureDevClass capture_dev;
static EspVideoCapture capture(capture_dev);
static Camera<EspVideoCapture> camera(capture);

// 最大 1920 幅 RGB565 の1行分。解像度を上げる場合は広げる。
static uint8_t row_buf[1920 * 2];
static uint8_t gray_buf[1920];
static bool camera_ready = false;

static bool init_camera() {
#if CAM_IO0_PIN >= 0
    pinMode(CAM_IO0_PIN, OUTPUT);
    digitalWrite(CAM_IO0_PIN, HIGH);  // モジュール電源イネーブル
    delay(20);  // 電源投入後 SCCB アクセス可能になるまで (docs/RPI_OV5647_ARDUINO.md 参照)
#endif
    ESPVideoCamConfigClass cam_config;
    cam_config.begin(CAM_SCCB_I2C_PORT, CAM_SCCB_SCL_PIN,
                     CAM_SCCB_SDA_PIN);
    ESPVideoCSIConfigClass csi_config;
    csi_config.begin(cam_config);
    if (!video.begin(csi_config)) return false;
    if (!capture_dev.begin(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, 2)) {
        return false;
    }
    // ISP で RGB565 へ変換して受ける (RAW のまま統計したい場合は
    // ESP_VIDEO_FORMAT_RAW8。RAW10 はアダプタ未対応)。
    if (!capture_dev.setFormat(ESP_VIDEO_FORMAT_RGB565)) return false;
    return capture_dev.startCapture();
}

void setup() {
    Serial.begin(115200);
    camera_ready = init_camera();
    if (!camera_ready) {
        Serial.println("ESP_Video CSI init failed");
        Serial.println("check: FFC cable direction, CAM_IO0, SCCB pins, PSRAM");
    }
}

void loop() {
    if (!camera_ready) {
        delay(1000);
        return;
    }
    // フレーム寸法はドライバが決める (OV5647 既定は RAW8 800x800)。
    // ROI は最大寸法で張り、実寸法は desc で確認する。
    RoiStatsSink sink(Roi(0, 0, 1920, 1920), 4,
                      gray_buf, sizeof(gray_buf));
    FrameDesc desc;
    if (!camera.capture_to(sink, row_buf, sizeof(row_buf), &desc)) {
        Serial.print("capture failed, error=");
        Serial.println(static_cast<int>(camera.last_error()));
        camera.clear();
        delay(1000);
        return;
    }
    Serial.print(desc.width);
    Serial.print("x");
    Serial.print(desc.height);
    Serial.print(" mean=");
    Serial.print(sink.stats.mean());
    Serial.print(" count=");
    Serial.println(sink.stats.count);
    delay(100);
}
