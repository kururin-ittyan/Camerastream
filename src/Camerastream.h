// Camerastream.h - Stream シリーズ カメラ行ストリーム処理コア
// Version 0.5.0
// カメラ (DVP / MIPI CSI-2) を統一的に扱うベース層のコア。
// C++11 ヘッダオンリー。コアは Arduino / 特定ドライバ非依存。
// 6原則: Low RAM / Low CPU / High Speed / High Quality / Low Storage /
//        Very Useful
//
// 位置付け: ドメイン層。センサー制御 (SCCB) はバックエンド型
// (例: CamerastreamOv5647.h)、フレーム取得はキャプチャ型
// (例: CamerastreamEsp32Dvp.h、ホストではモック、AVR では FIFO
// モジュールの SPI 読み出し) が担う。コアはバスもピンも知らない。
// 仮想関数は使わず、テンプレートによる静的ディスパッチのみ。
//
// 中核の考え方: フルフレームバッファを持たない。
// QQVGA RGB565 でも 160*120*2 = 38,400 バイトで、ATmega328P の
// SRAM 2KB には到底入らない。そこで処理は行ストリームで行う:
// キャプチャが行を1行ずつ供給し、sink がその場で統計・切り出し・
// 変換して捨てる。保持するのは行バッファと固定長統計だけ。
// ESP32 系のように PSRAM にフレームバッファを持てる環境でも、
// 同じ sink がそのまま使える (行供給がメモリ読みになるだけ)。
//
// キャプチャ概念 (Capture): 以下のメソッド集合を持つ小さな型。
//   bool begin_frame(FrameDesc &desc);   // フレーム開始と形式確定
//   bool read_row(uint16_t y, uint8_t *buf, uint16_t len);
//       // y 行目を buf へ。len は desc.row_bytes()。
//       // JPEG の場合は「行」ではなくチャンクとして扱い、
//       // desc.height はチャンク数とする (素通し意味論。
//       // デコードはしない)。1チャンクは row_buf_len 以下で、
//       // 全体を1チャンクで渡すアダプタでは JPEG 全体が
//       // row_buf (最大 64KB) に収まる必要がある。
//   void end_frame();                    // フレーム解放 (fb 返却等)
// 状態 (good/fail) はキャプチャではなく Camera 側が持つ。
//
// sink 概念 (Sink):
//   bool on_row(uint16_t y, const uint8_t *row, const FrameDesc &desc);
//       // false を返すと処理を打ち切り fail になる。
//
// 状態語彙は RAMstream / ROMstream / IMUstream と統一する:
// - good / fail、失敗は sticky。fail の間 capture 系はキャプチャに
//   触れず false を返す。
// - clear() は状態のみリセット。回復は clear() → 再試行の明示操作。
// - eof はカメラには意味を持たないため使わない (語彙だけ共通)。
#ifndef CAMERASTREAM_H
#define CAMERASTREAM_H

// AVR の avr-gcc には C++ 標準ヘッダ (<cstdint> 等) が無いため
// C ヘッダを使う (Phase 2 の教訓)
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define CAMERASTREAM_VERSION "0.5.0"

namespace camerastream {

enum StateBits {
    goodbit = 0,
    eofbit  = 1 << 0,  // Camerastream では使わない
    failbit = 1 << 1
};

enum class Error : uint8_t {
    None,
    Capture,        // キャプチャ失敗 (タイムアウト / fb 取得失敗等)
    IdentityMismatch,  // センサーID照合不一致 (制御バックエンド用)
    Transport,      // SCCB 等の制御輸送失敗
    NotBegun,       // begin 前の操作
    BadFormat,      // 未対応ピクセル形式・不正な記述
    SinkRejected    // sink が false を返した
};

enum class PixelFormat : uint8_t {
    Rgb565,   // 2 バイト/画素、リトルエンディアン想定 (ESP32 既定)
    Yuv422,   // 2 バイト/画素、YUYV 順想定
    Gray8,    // 1 バイト/画素
    Raw8,     // 1 バイト/画素 (ベイヤー生値。色復元はしない)
    Raw10,    // 10bit パック (ベイヤー生値。行バイト数は形式依存)
    Jpeg      // 可変長。素通しのみ
};

// 画素あたりバイト数。JPEG (可変長) と Raw10 (パック) は 0。
inline uint8_t bytes_per_pixel(PixelFormat f) {
    switch (f) {
        case PixelFormat::Rgb565:
        case PixelFormat::Yuv422: return 2;
        case PixelFormat::Gray8:
        case PixelFormat::Raw8:   return 1;
        case PixelFormat::Raw10:
        case PixelFormat::Jpeg:   return 0;
    }
    return 0;
}

struct FrameDesc {
    uint16_t width;
    uint16_t height;
    PixelFormat format;

    FrameDesc() : width(0), height(0), format(PixelFormat::Gray8) {}
    FrameDesc(uint16_t w, uint16_t h, PixelFormat f)
        : width(w), height(h), format(f) {}

    bool valid() const {
        if (format == PixelFormat::Jpeg) return width > 0;
        return width > 0 && height > 0;
    }
    // 1行のバイト数。JPEG では 0 (チャンク長はキャプチャ依存)。
    uint32_t row_bytes() const {
        return static_cast<uint32_t>(width) * bytes_per_pixel(format);
    }
    // フレーム全体のバイト数。JPEG では 0 (不明)。
    uint32_t frame_bytes() const { return row_bytes() * height; }
    // 指定 RAM 予算にフルフレームが乗るか。
    // JPEG / Raw10 は判定不能で false。
    bool fits_in_ram(uint32_t budget_bytes) const {
        // frame_bytes() の uint32 巻き戻りを避ける除算形の判定
        const uint32_t rb = row_bytes();
        return rb != 0 && height != 0 && rb <= budget_bytes / height;
    }
};

struct Roi {
    uint16_t x;
    uint16_t y;
    uint16_t width;
    uint16_t height;
    Roi() : x(0), y(0), width(0), height(0) {}
    Roi(uint16_t x_, uint16_t y_, uint16_t w, uint16_t h)
        : x(x_), y(y_), width(w), height(h) {}
    bool contains_row(uint16_t row) const {
        return row >= y && row < static_cast<uint32_t>(y) + height;
    }
    bool valid_for(const FrameDesc &d) const {
        return width > 0 && height > 0 &&
               static_cast<uint32_t>(x) + width <= d.width &&
               static_cast<uint32_t>(y) + height <= d.height;
    }
};

// ---- 画素変換 (整数演算のみ) ----

// RGB565 -> グレースケール (BT.601 近似: Y = 0.299R + 0.587G + 0.114B)
inline uint8_t rgb565_to_gray(uint16_t px) {
    const uint16_t r5 = static_cast<uint16_t>((px >> 11) & 0x1F);
    const uint16_t g6 = static_cast<uint16_t>((px >> 5) & 0x3F);
    const uint16_t b5 = static_cast<uint16_t>(px & 0x1F);
    const uint16_t r = static_cast<uint16_t>((r5 << 3) | (r5 >> 2));
    const uint16_t g = static_cast<uint16_t>((g6 << 2) | (g6 >> 4));
    const uint16_t b = static_cast<uint16_t>((b5 << 3) | (b5 >> 2));
    return static_cast<uint8_t>((77 * r + 150 * g + 29 * b) >> 8);
}

inline uint16_t gray_to_rgb565(uint8_t y) {
    const uint16_t r5 = static_cast<uint16_t>(y >> 3);
    const uint16_t g6 = static_cast<uint16_t>(y >> 2);
    const uint16_t b5 = static_cast<uint16_t>(y >> 3);
    return static_cast<uint16_t>((r5 << 11) | (g6 << 5) | b5);
}

// 1行をグレースケールへ変換し、画素数を返す。未対応形式は 0。
// out は desc.width バイト以上必要。YUV422 は YUYV 順の Y を抜く。
inline uint16_t row_to_gray(const FrameDesc &desc, const uint8_t *row,
                            uint8_t *out) {
    if (!row || !out) return 0;
    switch (desc.format) {
        case PixelFormat::Gray8:
        case PixelFormat::Raw8:
            memcpy(out, row, desc.width);
            return desc.width;
        case PixelFormat::Rgb565:
            for (uint16_t x = 0; x < desc.width; ++x) {
                const uint32_t i = static_cast<uint32_t>(x) * 2;
                const uint16_t px = static_cast<uint16_t>(
                    row[i] | (static_cast<uint16_t>(row[i + 1]) << 8));
                out[x] = rgb565_to_gray(px);
            }
            return desc.width;
        case PixelFormat::Yuv422:
            for (uint16_t x = 0; x < desc.width; ++x) {
                out[x] = row[static_cast<uint32_t>(x) * 2];  // YUYV
            }
            return desc.width;
        case PixelFormat::Raw10:
        case PixelFormat::Jpeg:
            return 0;
    }
    return 0;
}

// しきい値二値化 (ビットパック、MSB 先行)。出力バイト数を返す。
inline uint16_t threshold_row_packed(const uint8_t *gray, uint16_t n,
                                     uint8_t threshold, uint8_t *out) {
    if (!gray || !out) return 0;
    // out == gray (インプレース) でも壊れないようバイト単位で組み立てる
    const uint16_t out_bytes =
        static_cast<uint16_t>((static_cast<uint32_t>(n) + 7) / 8);
    for (uint16_t i = 0; i < out_bytes; ++i) {
        uint8_t bits = 0;
        for (uint16_t k = 0; k < 8; ++k) {
            const uint32_t x = static_cast<uint32_t>(i) * 8 + k;
            if (x < n && gray[x] >= threshold) {
                bits = static_cast<uint8_t>(bits | (0x80 >> k));
            }
        }
        out[i] = bits;
    }
    return out_bytes;
}

// 整数倍ダウンサンプル (水平、ブロック平均)。出力画素数を返す。
// factor は 1 以上。端の余り画素は切り捨てる。
inline uint16_t downsample_row_gray(const uint8_t *gray, uint16_t n,
                                    uint8_t factor, uint8_t *out) {
    if (!gray || !out || factor == 0) return 0;
    const uint16_t out_n = static_cast<uint16_t>(n / factor);
    for (uint16_t i = 0; i < out_n; ++i) {
        uint16_t sum = 0;
        for (uint8_t k = 0; k < factor; ++k) sum += gray[i * factor + k];
        out[i] = static_cast<uint8_t>(sum / factor);
    }
    return out_n;
}

// ---- 統計 (固定長、フレームを保持しない) ----

// 16階調ヒストグラム + 平均輝度。AVR でも 16*4+8 = 72 バイト程度。
struct GrayStats16 {
    uint32_t count;
    uint32_t sum;
    uint32_t hist[16];
    GrayStats16() { reset(); }
    void reset() {
        count = 0;
        sum = 0;
        for (int i = 0; i < 16; ++i) hist[i] = 0;
    }
    // 蓄積は飽和させる (巻き戻りで平均が壊れるより止まる方が安全)。
    // フレームごとに reset() するのが通常の使い方。
    void add(uint8_t y) {
        if (0xFFFFFFFFu - sum < y) return;  // 飽和したら凍結
        if (count != 0xFFFFFFFFu) ++count;
        sum += y;
        if (hist[y >> 4] != 0xFFFFFFFFu) ++hist[y >> 4];
    }
    void add_row(const uint8_t *gray, uint16_t n) {
        if (!gray) return;
        for (uint16_t i = 0; i < n; ++i) add(gray[i]);
    }
    uint8_t mean() const {
        return count ? static_cast<uint8_t>(sum / count) : 0;
    }
};

// 256階調ヒストグラム (opt-in)。uint32_t*256 = 1KB あるので
// ATmega328P (SRAM 2KB) では原則使わないこと。ESP32 向け。
struct GrayStats256 {
    uint32_t count;
    uint32_t sum;
    uint32_t hist[256];
    GrayStats256() { reset(); }
    void reset() {
        count = 0;
        sum = 0;
        for (int i = 0; i < 256; ++i) hist[i] = 0;
    }
    // 蓄積は飽和させる (巻き戻りで平均が壊れるより止まる方が安全)。
    // フレームごとに reset() するのが通常の使い方。
    void add(uint8_t y) {
        if (0xFFFFFFFFu - sum < y) return;  // 飽和したら凍結
        if (count != 0xFFFFFFFFu) ++count;
        sum += y;
        if (hist[y] != 0xFFFFFFFFu) ++hist[y];
    }
    void add_row(const uint8_t *gray, uint16_t n) {
        if (!gray) return;
        for (uint16_t i = 0; i < n; ++i) add(gray[i]);
    }
    uint8_t mean() const {
        return count ? static_cast<uint8_t>(sum / count) : 0;
    }
};

// フレーム間差分の要約。コアは前フレーム全体を保持しない:
// 前フレームの行は呼び出し側/バックエンドが供給する
// (PSRAM 上の前フレーム、FIFO 再読み等)。保持するのは統計のみ。
struct DiffStats {
    uint32_t count;
    uint32_t abs_sum;
    uint32_t changed;  // しきい値を超えて変化した画素数
    DiffStats() { reset(); }
    void reset() { count = 0; abs_sum = 0; changed = 0; }
    void add_row(const uint8_t *cur, const uint8_t *prev, uint16_t n,
                 uint8_t threshold) {
        if (!cur || !prev) return;
        for (uint16_t i = 0; i < n; ++i) {
            const int d = static_cast<int>(cur[i]) - static_cast<int>(prev[i]);
            const uint32_t ad = static_cast<uint32_t>(d < 0 ? -d : d);
            if (0xFFFFFFFFu - abs_sum < ad) continue;
            if (count != 0xFFFFFFFFu) ++count;
            abs_sum += ad;
            if (ad > threshold && changed != 0xFFFFFFFFu) ++changed;
        }
    }
    uint8_t mean_abs() const {
        return count ? static_cast<uint8_t>(abs_sum / count) : 0;
    }
};

// ---- sink 例 ----

// ROI + 間引き付き統計 sink。行バッファは呼び出し側が用意する
// (最大幅ぶん)。factor は行・列とも同じ間引き率 (最近傍)。
// 統計は GrayStats16 に蓄積する。
class RoiStatsSink {
public:
    RoiStatsSink(const Roi &roi, uint8_t factor, uint8_t *gray_buf,
                 uint16_t gray_buf_len)
        : roi_(roi), factor_(factor ? factor : 1), buf_(gray_buf),
          buf_len_(gray_buf_len) {}
    bool on_row(uint16_t y, const uint8_t *row, const FrameDesc &desc) {
        // ROI がフレームと交わらない / ゼロサイズは無言成功にしない
        // (統計0・平均0 が真っ黒と区別できないため)。
        if (roi_.width == 0 || roi_.height == 0 ||
            roi_.x >= desc.width || roi_.y >= desc.height || !buf_) {
            return false;
        }
        if (!roi_.contains_row(y)) return true;
        if (y >= desc.height) return true;
        if (((y - roi_.y) % factor_) != 0) return true;
        if (desc.width > buf_len_) return false;
        if (row_to_gray(desc, row, buf_) == 0) return false;
        // ROI がフレームより大きい場合はフレーム範囲へ切り詰める
        // (寸法がドライバ任せの構成で最大 ROI を張れるように)。
        uint32_t x_end = static_cast<uint32_t>(roi_.x) + roi_.width;
        if (x_end > desc.width) x_end = desc.width;
        for (uint32_t x = roi_.x; x < x_end; x += factor_) {
            stats.add(buf_[x]);
        }
        return true;
    }
    GrayStats16 stats;
private:
    Roi roi_;
    uint8_t factor_;
    uint8_t *buf_;
    uint16_t buf_len_;
};

// ---- カメラ本体 ----

template <typename Capture>
class Camera {
public:
    explicit Camera(Capture &capture)
        : capture_(capture), state_(goodbit), last_error_(Error::None) {}

    uint8_t state() const { return state_; }
    bool good() const { return state_ == goodbit; }
    bool fail() const { return (state_ & failbit) != 0; }
    explicit operator bool() const { return good(); }
    bool operator!() const { return !good(); }
    Error last_error() const { return last_error_; }
    void clear() { state_ = goodbit; last_error_ = Error::None; }

    // 1フレームを行ストリームで sink へ流す。
    // row_buf は desc.row_bytes() 以上必要 (JPEG は最大チャンク長)。
    // begin_frame が true を返した後は、成否によらず end_frame() を
    // 必ず呼んでフレームを解放する。begin_frame が false の場合は
    // キャプチャ側が自前の確保を解放済みであることが契約
    // (同梱アダプタは全てそうなっている)。
    template <typename Sink>
    bool capture_to(Sink &sink, uint8_t *row_buf, uint16_t row_buf_len,
                    FrameDesc *desc_out = 0) {
        if (fail()) return false;
        if (!row_buf || row_buf_len == 0) {
            return set_fail(Error::BadFormat);
        }
        FrameDesc desc;
        if (!capture_.begin_frame(desc)) {
            return set_fail(Error::Capture);
        }
        if (desc_out) *desc_out = desc;
        const uint32_t need = desc.row_bytes();
        if (!desc.valid() || desc.height == 0 ||
            (desc.format != PixelFormat::Jpeg &&
             (need == 0 || need > row_buf_len))) {
            // Raw10 (need==0) や高さ0 JPEG の空成功を防ぐ
            capture_.end_frame();
            return set_fail(Error::BadFormat);
        }
        for (uint16_t y = 0; y < desc.height; ++y) {
            const uint16_t len = static_cast<uint16_t>(
                desc.format == PixelFormat::Jpeg ? row_buf_len : need);
            if (!capture_.read_row(y, row_buf, len)) {
                capture_.end_frame();
                return set_fail(Error::Capture);
            }
            if (!sink.on_row(y, row_buf, desc)) {
                capture_.end_frame();
                return set_fail(Error::SinkRejected);
            }
        }
        capture_.end_frame();
        return true;
    }

private:
    bool set_fail(Error e) {
        state_ = static_cast<uint8_t>(state_ | failbit);
        last_error_ = e;
        return false;
    }
    Capture &capture_;
    uint8_t state_;
    Error last_error_;
};

} // namespace camerastream

#endif // CAMERASTREAM_H
