// CamerastreamEsp32Dvp.h - ESP32 系 DVP キャプチャアダプタ (opt-in)
// Version 0.5.2
// opt-in。esp32-camera (ESP32 / S2 / S3 の DVP 専用ドライバ) の
// camera_fb_t を Camerastream の行ストリーム概念へ写像する薄い層。
//
// 注意 (検証範囲の正直な切り分け):
// - ESP32 core 4.0.0 / XIAO_ESP32S3 で実コンパイル確認済み
//   (examples/CameraEsp32DvpBasic、実機は未実施)。
// - ホストではモック esp_camera.h に対する構文確認も行う。
// - カメラ初期化 (ピン配置・XCLK・フレームサイズ・PSRAM 有無) は
//   ボード依存が大きいためここでは行わない。esp_camera_init() 済み
//   前提で、fb の取得/行供給/返却だけを担う。
// - MIPI CSI-2 (ESP32-P4) は esp32-camera では扱えない。
//   公式 ESP_Video 経由のアダプタ CamerastreamEspVideo.h を使うこと
//   (docs/RPI_OV5647_ARDUINO.md 参照)。
#ifndef CAMERASTREAM_ESP32_DVP_H
#define CAMERASTREAM_ESP32_DVP_H

#if !defined(ARDUINO_ARCH_ESP32) && !defined(CAMERASTREAM_MOCK_ESP32)
#error "CamerastreamEsp32Dvp.h is for ESP32 (define CAMERASTREAM_MOCK_ESP32 for host syntax check)"
#endif

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_camera.h"

#include "Camerastream.h"

namespace camerastream {

inline PixelFormat esp32_pixformat_to_stream(pixformat_t f, bool &ok) {
    ok = true;
    switch (f) {
        case PIXFORMAT_RGB565:  return PixelFormat::Rgb565;
        case PIXFORMAT_YUV422:  return PixelFormat::Yuv422;
        case PIXFORMAT_GRAYSCALE: return PixelFormat::Gray8;
        case PIXFORMAT_RAW:     return PixelFormat::Raw8;
        case PIXFORMAT_JPEG:    return PixelFormat::Jpeg;
        default: ok = false;    return PixelFormat::Gray8;
    }
}

// esp32-camera の fb を行ストリームとして供給するキャプチャ型。
// JPEG の場合は fb 全体を1チャンクとして1行で渡す (素通し)。
// begin_frame が false の場合は fb を返却済み (保持しない)。
// 前フレーム保持中に呼んだ場合も、前フレームを返却してから
// false を返す (失敗時は解放済み、というコア契約に統一)。
// 次フレームが欲しい場合はもう一度 begin_frame を呼ぶこと。
class Esp32DvpCapture {
public:
    Esp32DvpCapture() : fb_(0), desc_(), stride_(0) {}

    bool begin_frame(FrameDesc &desc) {
        if (fb_) {  // 前フレーム保持中: 解放して失敗 (契約統一)
            end_frame();
            return false;
        }
        fb_ = esp_camera_fb_get();
        if (!fb_) return false;
        bool ok = false;
        const PixelFormat format =
            esp32_pixformat_to_stream(fb_->format, ok);
        desc = FrameDesc(static_cast<uint16_t>(fb_->width),
                         static_cast<uint16_t>(fb_->height), format);
        if (!ok || !fb_->buf) {
            end_frame();
            return false;
        }
        if (format == PixelFormat::Jpeg) {
            // チャンク意味論: height=1、width はバイト長ではないので
            // desc は参考値。実長は jpeg_len() で取ること。
            desc.height = 1;
            if (fb_->len == 0 || !desc.valid()) {
                end_frame();
                return false;
            }
        } else {
            // 短い fb を黙って受けない (行バッファ残留値を返さない)。
            // stride パディングは read_row で吸収する。ただし len が
            // height で割り切れない構成 (最終行パディング省略等) では
            // stride 推定がずれるため受け付けない
            // (CamerastreamEspVideo.h 側と同一契約)。
            if (!desc.valid() || fb_->len % desc.height != 0 ||
                fb_->len / desc.height < desc.row_bytes()) {
                end_frame();
                return false;
            }
            stride_ = static_cast<uint32_t>(fb_->len / desc.height);
        }
        desc_ = desc;
        return true;
    }

    bool read_row(uint16_t y, uint8_t *buf, uint16_t len) {
        if (!fb_ || !buf) return false;
        if (desc_.format == PixelFormat::Jpeg) {
            if (y != 0 || len < fb_->len) return false;
            memcpy(buf, fb_->buf, fb_->len);
            return true;
        }
        if (y >= desc_.height || len < desc_.row_bytes()) return false;
        memcpy(buf, fb_->buf + static_cast<size_t>(y) * stride_,
               desc_.row_bytes());
        return true;
    }

    void end_frame() {
        if (fb_) {
            esp_camera_fb_return(fb_);
            fb_ = 0;
        }
        stride_ = 0;
    }

    // JPEG の実バイト長。非 JPEG・未取得では 0。
    size_t jpeg_len() const {
        return (fb_ && desc_.format == PixelFormat::Jpeg) ? fb_->len : 0;
    }

private:
    camera_fb_t *fb_;
    FrameDesc desc_;
    uint32_t stride_;
};

} // namespace camerastream

#endif // CAMERASTREAM_ESP32_DVP_H
