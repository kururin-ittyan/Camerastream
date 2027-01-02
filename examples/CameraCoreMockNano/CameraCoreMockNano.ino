// Camerastream コア最小スケッチ (Arduino 実コンパイル確認用)
// 実カメラは使わず、モック行供給で統計処理だけを回す。
// Nano classic / Uno R3 では実フレームを保持できないため、
// 行ストリーム + 統計が現実的な処理形になる (docs/FEASIBILITY.md)。
// OV5647 モード表もモック SCCB へ適用して書き込み数を表示する
// (表は AVR では PROGMEM 配置。実センサーへの適用ではない)。
// ArduChip FIFO バックエンドもモック SPI で1フレーム回す
// (実モジュールへの接続ではない。Arduino SPI 輸送の実コンパイル
// 確認も兼ねる)。
// OV2640 モード表もモック SCCB へ適用する (XCLK 20MHz 前提の表。
// 実センサーへの適用ではない)。
// Version 0.5.2
// ビルド例 (リポジトリルートから):
//   arduino-cli compile --fqbn arduino:avr:nano
//     --library "$PWD" examples/CameraCoreMockNano
#include "Camerastream.h"
#include "CamerastreamOv5647.h"
#include "CamerastreamOv5647Modes.h"
#include "CamerastreamOv2640.h"
#include "CamerastreamOv2640Modes.h"
#include "CamerastreamArduChip.h"
#include "CamerastreamArduChipArduinoSpi.h"

using namespace camerastream;

// モックキャプチャ: QQVGA Gray8 のグラデーションを生成する。
// 実機では FIFO モジュールの SPI 読み出し等に差し替える。
struct MockCapture {
    bool begin_frame(FrameDesc &desc) {
        desc = FrameDesc(160, 120, PixelFormat::Gray8);
        return true;
    }
    bool read_row(uint16_t y, uint8_t *buf, uint16_t len) {
        if (len < 160) return false;
        for (uint16_t x = 0; x < 160; ++x) {
            buf[x] = static_cast<uint8_t>((x + y) & 0xFF);
        }
        return true;
    }
    void end_frame() {}
};

// モック SCCB: チップIDだけ返し、書き込み数を数える。
// 実機では Wirestream 等の I2C 輸送に差し替える。
struct MockSccb {
    uint16_t write_count;
    MockSccb() : write_count(0) {}
    bool readReg16(uint16_t reg, uint8_t &value) {
        if (reg == 0x300A) { value = 0x56; return true; }
        if (reg == 0x300B) { value = 0x47; return true; }
        value = 0;
        return true;
    }
    bool writeReg16(uint16_t, uint8_t) {
        ++write_count;
        return true;
    }
};

static MockCapture capture;
static Camera<MockCapture> camera(capture);
static uint8_t row_buf[160];
static uint8_t gray_buf[160];
static MockSccb sccb;
static Ov5647<MockSccb> sensor(sccb);

// モック SCCB 8bit 版: OV2640 の PID だけ返し、書き込み数を数える。
struct MockSccb8 {
    uint16_t write_count;
    MockSccb8() : write_count(0) {}
    bool readReg8(uint8_t reg, uint8_t &value) {
        value = (reg == 0x0A) ? 0x26 : 0;
        return true;
    }
    bool writeReg8(uint8_t, uint8_t) {
        ++write_count;
        return true;
    }
};

static MockSccb8 sccb8;
static Ov2640<MockSccb8> sensor2640(sccb8);


// モック ArduChip SPI: TEST1 疎通と FIFO 長を返し、バースト読みでは
// QQVGA Gray8 のグラデーションを生成する (先頭ダミー世代)。
// 実機では ArduChipArduinoSpi (CS ピン指定) に差し替える。
struct MockArduSpi {
    uint8_t test1;
    uint32_t fifo_pos;
    bool burst_first;
    MockArduSpi() : test1(0), fifo_pos(0), burst_first(false) {}
    bool writeReg(uint8_t reg, uint8_t value) {
        if (reg == 0x00) test1 = value;
        if (reg == 0x04 && (value & 0x02)) fifo_pos = 0;
        if (reg == 0x04 && (value & 0x10)) fifo_pos = 0;
        return true;
    }
    bool readReg(uint8_t reg, uint8_t &value) {
        if (reg == 0x00) { value = test1; return true; }
        if (reg == 0x41) { value = 0x08; return true; }  // CAP_DONE
        if (reg == 0x42) { value = 19200 & 0xFF; return true; }
        if (reg == 0x43) { value = (19200 >> 8) & 0xFF; return true; }
        value = 0;
        return true;
    }
    bool burstBegin() { burst_first = true; return true; }
    bool burstRead(uint8_t *buf, uint16_t len) {
        for (uint16_t i = 0; i < len; ++i) {
            if (burst_first) {  // 先頭ダミーバイト
                buf[i] = 0xEE;
                burst_first = false;
                continue;
            }
            const uint32_t pos = fifo_pos++;
            buf[i] = static_cast<uint8_t>(((pos % 160) + (pos / 160)) & 0xFF);
        }
        return true;
    }
    void burstEnd() {}
};

static MockArduSpi ardu_spi;
static ArduChip<MockArduSpi> ardu_chip(ardu_spi);
// 実機用 SPI 輸送 (CS=D10)。モック例では初期化だけ行う。
static ArduChipArduinoSpi real_spi(10);

void setup() {
    Serial.begin(115200);
    real_spi.begin();  // 実機ではこの輸送で ArduChip を駆動する
    // フレームサイズと RAM 判定の表示
    FrameDesc qqvga(160, 120, PixelFormat::Rgb565);
    Serial.print("QQVGA RGB565 frame bytes: ");
    Serial.println(qqvga.frame_bytes());
    Serial.print("fits in Nano SRAM 2KB: ");
    Serial.println(qqvga.fits_in_ram(2048) ? "yes" : "no");

    // OV5647 800x640 モード表をモック SCCB へ適用する。
    // 表を直接参照するので、他モードの表はリンク時に落ちる。
    if (sensor.begin()) {
        Ov5647TableReader reset_reader = {kOv5647MipiResetTable};
        const uint16_t reset_count = static_cast<uint16_t>(
            sizeof(kOv5647MipiResetTable) / sizeof(RegEntry));
        Ov5647TableReader mode_reader = {
            kOv5647Mipi800x640Raw8_50fpsTable};
        const uint16_t mode_count = static_cast<uint16_t>(
            sizeof(kOv5647Mipi800x640Raw8_50fpsTable) /
            sizeof(RegEntry));
        const bool ok =
            sensor.apply_table_from(
                reset_count, reset_reader,
                [](uint8_t ms) { delay(ms); }) &&
            sensor.apply_table_from(
                mode_count, mode_reader,
                [](uint8_t ms) { delay(ms); }) &&
            sensor.set_streaming_mipi(false);
        Serial.print("OV5647 mode table writes: ");
        Serial.print(sccb.write_count);
        Serial.print(" ok=");
        Serial.println(ok ? "yes" : "no");
    }

    // OV2640 240x240 RGB565 LE モード表をモック SCCB へ適用する
    // (共通初期化表 + モード表 + 出力サイズ設定)。
    if (sensor2640.begin()) {
        const bool ok = ov2640_apply_mode(
            sensor2640, Ov2640Mode::Dvp240x240Rgb565Le25fps,
            [](uint8_t ms) { delay(ms); });
        Serial.print("OV2640 mode table writes: ");
        Serial.print(sccb8.write_count);
        Serial.print(" ok=");
        Serial.println(ok ? "yes" : "no");
    }

    // ArduChip FIFO バックエンドをモック SPI で1フレーム回す。
    // QQVGA Gray8 を行ストリームで統計し、平均輝度を表示する。
    if (ardu_chip.begin()) {
        auto capture = make_arduchip_capture(
            ardu_chip, FrameDesc(160, 120, PixelFormat::Gray8), 1000,
            []() { return static_cast<uint32_t>(millis()); },
            [](uint32_t ms) { delay(ms); });
        Camera<decltype(capture)> fifo_camera(capture);
        RoiStatsSink fifo_sink(Roi(0, 0, 160, 120), 2,
                               gray_buf, sizeof(gray_buf));
        const bool ok = fifo_camera.capture_to(
            fifo_sink, row_buf, sizeof(row_buf));
        Serial.print("ArduChip mock FIFO mean=");
        Serial.print(fifo_sink.stats.mean());
        Serial.print(" count=");
        Serial.print(fifo_sink.stats.count);
        Serial.print(" ok=");
        Serial.println(ok ? "yes" : "no");
    }
}

void loop() {
    RoiStatsSink sink(Roi(0, 0, 160, 120), 2, gray_buf, sizeof(gray_buf));
    if (!camera.capture_to(sink, row_buf, sizeof(row_buf))) {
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
    delay(1000);
}
