// CamerastreamArduChipArduinoSpi.h - ArduChip 用 Arduino SPI 輸送
// Version 0.5.2 (opt-in)
// CamerastreamArduChip.h の SPI Transport 概念を Arduino SPI で
// 実装する薄いアダプタ。ArduChip は SPI mode 0 固定、SCLK 最大
// 8MHz のため、クロック指定は 8MHz で頭打ちにする。
// SPI バス共有時はトランザクション境界を守り、バースト読み中は
// 他デバイスへ切り替えない (CS 保持は burstBegin/burstEnd 間)。
// 実機未確認 (実コンパイルのみ)。配線・レベル変換は
// docs/FIFO_BACKEND.md 10節参照。
#ifndef CAMERASTREAM_ARDUCHIP_ARDUINO_SPI_H
#define CAMERASTREAM_ARDUCHIP_ARDUINO_SPI_H

#ifndef ARDUINO
#error "CamerastreamArduChipArduinoSpi.h is for Arduino"
#endif

#include <Arduino.h>
#include <SPI.h>
#include <stdint.h>

namespace camerastream {

class ArduChipArduinoSpi {
public:
    explicit ArduChipArduinoSpi(uint8_t cs_pin,
                                uint32_t clock_hz = 8000000UL)
        : cs_pin_(cs_pin),
          clock_hz_(clock_hz > 8000000UL ? 8000000UL : clock_hz),
          burst_active_(false) {}

    // CS ピンと SPI バスの初期化。ArduChip::begin() の前に呼ぶ。
    void begin() {
        pinMode(cs_pin_, OUTPUT);
        digitalWrite(cs_pin_, HIGH);
        SPI.begin();
    }

    bool writeReg(uint8_t reg, uint8_t value) {
        if (burst_active_) return false;
        SPI.beginTransaction(settings());
        digitalWrite(cs_pin_, LOW);
        SPI.transfer(static_cast<uint8_t>(0x80 | (reg & 0x7F)));
        SPI.transfer(value);
        digitalWrite(cs_pin_, HIGH);
        SPI.endTransaction();
        return true;
    }

    bool readReg(uint8_t reg, uint8_t &value) {
        if (burst_active_) return false;
        SPI.beginTransaction(settings());
        digitalWrite(cs_pin_, LOW);
        SPI.transfer(static_cast<uint8_t>(reg & 0x7F));
        value = SPI.transfer(0x00);
        digitalWrite(cs_pin_, HIGH);
        SPI.endTransaction();
        return true;
    }

    bool burstBegin() {
        if (burst_active_) return false;
        SPI.beginTransaction(settings());
        digitalWrite(cs_pin_, LOW);
        SPI.transfer(0x3C);  // FIFO バースト読みコマンド
        burst_active_ = true;
        return true;
    }

    bool burstRead(uint8_t *buf, uint16_t len) {
        if (!burst_active_ || !buf) return false;
        for (uint16_t i = 0; i < len; ++i) {
            buf[i] = SPI.transfer(0x00);
        }
        return true;
    }

    void burstEnd() {
        if (!burst_active_) return;
        digitalWrite(cs_pin_, HIGH);
        SPI.endTransaction();
        burst_active_ = false;
    }

private:
    SPISettings settings() const {
        return SPISettings(clock_hz_, MSBFIRST, SPI_MODE0);
    }
    uint8_t cs_pin_;
    uint32_t clock_hz_;
    bool burst_active_;
};

} // namespace camerastream

#endif // CAMERASTREAM_ARDUCHIP_ARDUINO_SPI_H
