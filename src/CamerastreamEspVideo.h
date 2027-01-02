// CamerastreamEspVideo.h - ESP_Video (esp_video) キャプチャアダプタ (opt-in)
// Version 0.5.2
// opt-in。arduino-esp32 コア同梱の公式 ESP_Video ライブラリ
// (ESP-IDF esp_video / esp_cam_sensor のラッパー) が dequeue する
// フレームバッファを、Camerastream の行ストリーム概念へ写像する薄い層。
// 主対象は ESP32-P4 の MIPI CSI-2 (Raspberry Pi Camera v1 / OV5647 等)。
// ESP32 / S2 / S3 の DVP は CamerastreamEsp32Dvp.h (esp32-camera) が担当。
//
// 分担 (重要): センサー初期化・SCCB・CSI 受信・ISP 変換は
// ESP_Video / esp_cam_sensor 側の仕事で、このアダプタは行供給だけを担う。
// esp_cam_sensor には OV5647 ドライバが同梱されており (core 4.0.0 の
// ESP32-P4 向け prebuilt libs で CONFIG_CAMERA_OV5647 有効を確認済み)、
// CamerastreamOv5647Modes.h の表を同じセンサーへ二重に適用してはいけない
// (SCCB マスタが競合し、モード設定も上書きし合う)。同梱表は
// SCCB 制御だけを自前で行う構成・検証用として残す。
// 詳細は docs/RPI_OV5647_ARDUINO.md 参照。
//
// 形式の扱い:
// - RGB565 / YUV422_YUYV / GRAY8 / RAW8 は行ストリーム統計にそのまま使える。
//   RGB565 のバイト順はリトルエンディアン想定 (コアの前提)。
//   ISP 出力の実バイト順は実機で要確認 (docs/RPI_OV5647_ARDUINO.md 参照)。
// - RAW10 はパック形式でコアの row_bytes() が 0 になるため、
//   このアダプタでは受け付けない (begin_frame が false)。
//   統計には ISP で RGB565 / GRAY8 へ変換した形式を使うこと。
//   RAW8 のままならベイヤー生値の統計として使える。
// - JPEG は素通し (1チャンク意味論、実長は jpeg_len())。
// - RGB888 / YUV420 / YUV422_UYVY / RAW12 は未対応 (begin_frame が false)。
//
// 注意 (検証範囲): ESP32 core 4.0.0 / esp32p4 (PSRAM 有効) で
// examples/CameraEsp32P4CsiOv5647 の実コンパイル確認済み (構文・リンクまで)。
// 実機 (実モジュールでの映像取得) は未実施。
#ifndef CAMERASTREAM_ESP_VIDEO_H
#define CAMERASTREAM_ESP_VIDEO_H

#if !defined(ARDUINO_ARCH_ESP32) && !defined(CAMERASTREAM_MOCK_ESP32)
#error "CamerastreamEspVideo.h is for ESP32 (define CAMERASTREAM_MOCK_ESP32 for host syntax check)"
#endif

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <utility>

#include <ESP_Video.h>

#include "Camerastream.h"

namespace camerastream {

inline PixelFormat esp_video_format_to_stream(esp_video_format_t f,
                                              bool &ok) {
    ok = true;
    switch (f) {
        case ESP_VIDEO_FORMAT_RGB565:     return PixelFormat::Rgb565;
        case ESP_VIDEO_FORMAT_YUV422_YUYV: return PixelFormat::Yuv422;
        case ESP_VIDEO_FORMAT_GRAY8:      return PixelFormat::Gray8;
        case ESP_VIDEO_FORMAT_RAW8:       return PixelFormat::Raw8;
        case ESP_VIDEO_FORMAT_JPEG:       return PixelFormat::Jpeg;
        default: ok = false;              return PixelFormat::Gray8;
    }
}

// ESPVideoCaptureDevClass (begin / setFormat / startCapture 済み前提) から
// 1フレームを dequeue し、行単位で供給するキャプチャ型。
// フレームバッファ自体は PSRAM 上のドライバ所有で、Camerastream 側は
// 行バッファと統計だけを持つ。end_frame() でバッファをドライバへ返す。
// begin_frame が false の場合はバッファを返却済み (保持しない)。
// 前フレーム保持中に呼んだ場合も、前フレームを返却してから
// false を返す (失敗時は解放済み、というコア契約に統一)。
// 次フレームが欲しい場合はもう一度 begin_frame を呼ぶこと。
class EspVideoCapture {
public:
    explicit EspVideoCapture(ESPVideoCaptureDevClass &dev) : dev_(dev) {}

    bool begin_frame(FrameDesc &desc) {
        if (buffer_.valid()) {  // 前フレーム保持中: 解放して失敗
            end_frame();
            return false;
        }
        buffer_ = dev_.captureBuffer();
        if (!buffer_.valid() || !buffer_.data()) {
            end_frame();
            return false;
        }
        bool ok = false;
        const PixelFormat format =
            esp_video_format_to_stream(buffer_.formatType(), ok);
        if (!ok) {
            end_frame();
            return false;
        }
        desc = FrameDesc(static_cast<uint16_t>(buffer_.getWidth()),
                         static_cast<uint16_t>(buffer_.getHeight()),
                         format);
        if (format == PixelFormat::Jpeg) {
            // チャンク意味論: height=1。実長は jpeg_len() で取ること。
            desc.height = 1;
            if (buffer_.size() == 0 || !desc.valid()) {
                end_frame();
                return false;
            }
            return true;
        }
        if (!desc.valid()) {
            end_frame();
            return false;
        }
        // stride (行ピッチ) はパディングを含み得るので実サイズから求める。
        // size() が stride*height でない構成 (最終行パディング省略等)
        // では推定がずれるため、割り切れない場合は受け付けない。
        if (buffer_.size() % desc.height != 0) {
            end_frame();
            return false;
        }
        const uint32_t stride =
            static_cast<uint32_t>(buffer_.size() / desc.height);
        if (stride < desc.row_bytes()) {
            end_frame();
            return false;
        }
        return true;
    }

    bool read_row(uint16_t y, uint8_t *buf, uint16_t len) {
        if (!buffer_.valid() || !buf) return false;
        if (buffer_.formatType() == ESP_VIDEO_FORMAT_JPEG) {
            if (y != 0 || len < buffer_.size()) return false;
            memcpy(buf, buffer_.data(), buffer_.size());
            return true;
        }
        const uint32_t height = buffer_.getHeight();
        if (y >= height) return false;
        bool ok = false;
        const PixelFormat format =
            esp_video_format_to_stream(buffer_.formatType(), ok);
        const uint32_t row_bytes =
            static_cast<uint32_t>(buffer_.getWidth()) *
            bytes_per_pixel(format);
        if (!ok || len < row_bytes) return false;
        const uint32_t stride =
            static_cast<uint32_t>(buffer_.size() / height);
        // stride にパディングがあっても行データぶんだけを写す。
        memcpy(buf, buffer_.data() + static_cast<size_t>(y) * stride,
               row_bytes);
        return true;
    }

    void end_frame() {
        if (buffer_.valid()) buffer_.end();
        buffer_ = ESPVideoBufferClass();
    }

    size_t jpeg_len() const {
        return buffer_.formatType() == ESP_VIDEO_FORMAT_JPEG
                   ? buffer_.size()
                   : 0;
    }

private:
    ESPVideoCaptureDevClass &dev_;
    ESPVideoBufferClass buffer_;
};

} // namespace camerastream

#endif // CAMERASTREAM_ESP_VIDEO_H
