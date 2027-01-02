// CamerastreamOv5647.h - OV5647 SCCB 制御バックエンド
// Version 0.5.2
// 5MP センサー OV5647 の制御面のみ。映像面 (MIPI CSI-2 / DVP) は
// ボード側レシーバの仕事で、ここでは扱わない (docs/FEASIBILITY.md 参照)。
//
// 輸送概念 (Transport): SCCB は I2C 互換で、16bit レジスタアドレス。
//   bool writeReg16(uint16_t reg, uint8_t value);
//   bool readReg16(uint16_t reg, uint8_t &value);
// Wirestream で実装する場合は Addr7<0x36> の Device に対して
// レジスタアドレス2バイトを前置する薄いアダプタを書く (duck typing)。
// 状態は Ov5647 側が持ち、輸送は成否だけを返す。
//
// レジスタ表の番兵規約 (ユーザー表にも同じ規約を使う):
//   reg == kRegDelay (0xeeee): value を ms 単位の遅延として扱う。
//       遅延関数付き apply_table でのみ有効。遅延関数なし版に
//       渡すと、黙って飛ばさず Error::BadFormat で失敗する。
//   reg == kRegEnd (0xffff): 表の終端。以降のエントリは読まない。
// 初期化モード表そのものは opt-in ヘッダ
// CamerastreamOv5647Modes.h にある (Espressif esp_cam_sensor 由来、
// Apache-2.0。docs/OV5647_INIT_TABLE.md 参照)。DVP / FIFO 用の表は
// 出典が無いため同梱せず、その構成ではユーザー表を apply_table で
// 適用すること。
#ifndef CAMERASTREAM_OV5647_H
#define CAMERASTREAM_OV5647_H

#include <stddef.h>
#include <stdint.h>

#include "Camerastream.h"

namespace camerastream {

struct RegEntry {
    uint16_t reg;
    uint8_t value;
};

// 同梱モード表 (CamerastreamOv5647Modes.h) が実在するモードだけを
// 列挙する。いずれも MIPI CSI-2 2lane、XCLK 24MHz 入力前提。
// 0.1.0 の寸法だけの enum (Qvga / Vga 等) は 0.2.0 で廃止した。
enum class Ov5647Mode : uint8_t {
    Mipi800x640Raw8_50fps,
    Mipi800x800Raw8_50fps,
    Mipi800x1280Raw8_50fps,
    Mipi1280x960Raw10Binning45fps,
    Mipi1920x1080Raw10_30fps
};

struct Ov5647ModeInfo {
    uint16_t width;
    uint16_t height;
    uint8_t fps;
    uint8_t bits_per_pixel;  // RAW8 なら 8、RAW10 なら 10
    bool binning;
};

inline Ov5647ModeInfo ov5647_mode_info(Ov5647Mode mode) {
    Ov5647ModeInfo info = {0, 0, 0, 0, false};
    switch (mode) {
        case Ov5647Mode::Mipi800x640Raw8_50fps:
            info.width = 800; info.height = 640;
            info.fps = 50; info.bits_per_pixel = 8; break;
        case Ov5647Mode::Mipi800x800Raw8_50fps:
            info.width = 800; info.height = 800;
            info.fps = 50; info.bits_per_pixel = 8; break;
        case Ov5647Mode::Mipi800x1280Raw8_50fps:
            info.width = 800; info.height = 1280;
            info.fps = 50; info.bits_per_pixel = 8; break;
        case Ov5647Mode::Mipi1280x960Raw10Binning45fps:
            info.width = 1280; info.height = 960;
            info.fps = 45; info.bits_per_pixel = 10;
            info.binning = true; break;
        case Ov5647Mode::Mipi1920x1080Raw10_30fps:
            info.width = 1920; info.height = 1080;
            info.fps = 30; info.bits_per_pixel = 10; break;
    }
    return info;
}

// モードのフレーム記述。RAW10 は PixelFormat::Raw10
// (パック形式のため row_bytes() は 0。帯域計算には
// required_bitrate(desc, fps, 10) を使うこと)。
inline FrameDesc ov5647_mode_desc(Ov5647Mode mode) {
    const Ov5647ModeInfo info = ov5647_mode_info(mode);
    return FrameDesc(info.width, info.height,
                     info.bits_per_pixel == 10 ? PixelFormat::Raw10
                                               : PixelFormat::Raw8);
}

// 必要帯域の概算 (bit/s)。bits_per_pixel は RAW10 なら 10、
// RGB565/YUV422 なら 16。ブランキング等の余裕は含まない概算。
inline uint32_t required_bitrate(const FrameDesc &desc, uint16_t fps,
                                 uint8_t bits_per_pixel) {
    const uint32_t pixels =
        static_cast<uint32_t>(desc.width) * desc.height;
    // pixels * fps * bpp は 32bit を超え得るので 64bit で計算
    const uint64_t bps = static_cast<uint64_t>(pixels) * fps * bits_per_pixel;
    return bps > 0xFFFFFFFFull ? 0xFFFFFFFFu
                               : static_cast<uint32_t>(bps);
}

namespace detail {
// RAM 上の表をそのまま読む reader (apply_table_from 用)。
struct RegEntryArrayReader {
    const RegEntry *entries;
    RegEntry operator()(uint16_t index) const { return entries[index]; }
};
struct NoDelay {
    void operator()(uint8_t) const {}
};
} // namespace detail

template <typename Transport>
class Ov5647 {
public:
    static const uint8_t kSccbAddr7 = 0x36;
    static const uint16_t kRegChipIdHigh = 0x300A;
    static const uint16_t kRegChipIdLow = 0x300B;
    static const uint16_t kRegModeSelect = 0x0100;
    static const uint16_t kRegSoftReset = 0x0103;
    static const uint16_t kRegMipiCtrl00 = 0x4800;
    // 表の番兵 (ヘッダ冒頭の規約参照)
    static const uint16_t kRegDelay = 0xeeee;
    static const uint16_t kRegEnd = 0xffff;
    // 0x4800 のビット (MIPI clock lane 制御)
    static const uint8_t kMipiClockLaneGate = 0x20;
    static const uint8_t kMipiBusIdle = 0x04;
    static const uint8_t kMipiClockLaneDisable = 0x01;
    static const uint8_t kChipIdHigh = 0x56;
    static const uint8_t kChipIdLow = 0x47;

    explicit Ov5647(Transport &transport)
        : transport_(transport), state_(goodbit),
          last_error_(Error::None), begun_(false), streaming_(false) {}

    uint8_t state() const { return state_; }
    bool good() const { return state_ == goodbit; }
    bool fail() const { return (state_ & failbit) != 0; }
    explicit operator bool() const { return good(); }
    bool operator!() const { return !good(); }
    Error last_error() const { return last_error_; }
    bool begun() const { return begun_; }
    bool streaming() const { return streaming_; }
    void clear() { state_ = goodbit; last_error_ = Error::None; }
    // 手順関数 (apply_mode 等) が検証失敗を sticky fail として
    // 伝播するための口。戻り値は常に false。
    bool fail_with(Error e) { return set_fail(e); }

    // チップID照合。不一致なら設定を一切書かず IdentityMismatch。
    // 再 begin の失敗 (fail 中の呼び出し含む) では begun を落とす。
    // clear() だけで ID 再照合を迂回して設定を書けないようにする
    // ためで、回復は clear() -> begin() 成功が必須。
    bool begin() {
        begun_ = false;
        if (fail()) { streaming_ = false; return false; }
        uint8_t hi = 0, lo = 0;
        if (!transport_.readReg16(kRegChipIdHigh, hi) ||
            !transport_.readReg16(kRegChipIdLow, lo)) {
            streaming_ = false;
            return set_fail(Error::Transport);
        }
        if (hi != kChipIdHigh || lo != kChipIdLow) {
            streaming_ = false;
            return set_fail(Error::IdentityMismatch);
        }
        begun_ = true;
        return true;
    }

    // 状態チェック付きの単発読み書き (begin 前・fail 中は触らない)。
    bool write_reg(uint16_t reg, uint8_t value) {
        if (!ready()) return false;
        if (!transport_.writeReg16(reg, value)) {
            return set_fail(Error::Transport);
        }
        if (reg == kRegModeSelect) streaming_ = (value & 0x01) != 0;
        if (reg == kRegSoftReset && (value & 0x01)) streaming_ = false;
        return true;
    }
    bool read_reg(uint16_t reg, uint8_t &value) {
        if (!ready()) return false;
        if (!transport_.readReg16(reg, value)) {
            return set_fail(Error::Transport);
        }
        return true;
    }

    bool soft_reset() {
        if (!write_reg(kRegSoftReset, 0x01)) return false;
        streaming_ = false;
        return true;
    }

    // レジスタ表の適用。途中で失敗したら即打ち切り fail
    // (失敗時点で番兵・失敗箇所の直前までは書かれている)。
    // 回復は clear() -> begin() -> モード適用からやり直すこと。
    // 表の内容の正しさは呼び出し側責任 (出典のある表を使うこと)。
    // 番兵規約はヘッダ冒頭参照。遅延番兵を含む表には
    // delay_fn 付き版を使うこと (なし版は BadFormat で失敗する)。
    bool apply_table(const RegEntry *entries, uint16_t count) {
        if (!entries && count > 0) {
            if (!ready()) return false;
            return set_fail(Error::BadFormat);
        }
        detail::RegEntryArrayReader reader = {entries};
        return apply_impl<false>(count, reader, detail::NoDelay());
    }

    // delay_fn は void(uint8_t ms) 相当の呼び出し可能型
    // (Arduino なら [](uint8_t ms) { delay(ms); } 等)。
    template <typename DelayFn>
    bool apply_table(const RegEntry *entries, uint16_t count,
                     DelayFn delay_fn) {
        if (!entries && count > 0) {
            if (!ready()) return false;
            return set_fail(Error::BadFormat);
        }
        detail::RegEntryArrayReader reader = {entries};
        return apply_impl<true>(count, reader, delay_fn);
    }

    // reader 経由の表適用。reader は RegEntry(uint16_t index) 相当。
    // AVR の PROGMEM 表を RAM に展開せず読むための経路
    // (CamerastreamOv5647Modes.h の Ov5647TableReader 参照)。
    template <typename Reader, typename DelayFn>
    bool apply_table_from(uint16_t count, Reader reader,
                          DelayFn delay_fn) {
        return apply_impl<true>(count, reader, delay_fn);
    }
    template <typename Reader>
    bool apply_table_from(uint16_t count, Reader reader) {
        return apply_impl<false>(count, reader, detail::NoDelay());
    }

    // 汎用 stream 開始/停止 (0x0100 のみ)。
    bool set_streaming(bool on) {
        if (!write_reg(kRegModeSelect, on ? 0x01 : 0x00)) return false;
        streaming_ = on;
        return true;
    }

    // MIPI CSI-2 用 stream 開始/停止。clock lane 制御 (0x4800) を
    // 先に書き、次に 0x0100 を書く。OV5647 は非連続クロック
    // (ブランキング中は clock lane をゲート) 前提の設定。
    bool set_streaming_mipi(bool on) {
        uint8_t ctrl = static_cast<uint8_t>(kMipiBusIdle |
                                            kMipiClockLaneGate);
        if (!on) ctrl = static_cast<uint8_t>(ctrl |
                                             kMipiClockLaneDisable);
        if (!write_reg(kRegMipiCtrl00, ctrl)) return false;
        return set_streaming(on);
    }

private:
    template <bool HasDelay, typename Reader, typename DelayFn>
    bool apply_impl(uint16_t count, Reader reader, DelayFn delay_fn) {
        if (!ready()) return false;
        for (uint16_t i = 0; i < count; ++i) {
            const RegEntry entry = reader(i);
            if (entry.reg == kRegEnd) return true;
            if (entry.reg == kRegDelay) {
                if (!HasDelay) return set_fail(Error::BadFormat);
                delay_fn(entry.value);
                continue;
            }
            if (!transport_.writeReg16(entry.reg, entry.value)) {
                return set_fail(Error::Transport);
            }
            if (entry.reg == kRegModeSelect) {
                streaming_ = (entry.value & 0x01) != 0;
            }
            if (entry.reg == kRegSoftReset && (entry.value & 0x01)) {
                streaming_ = false;
            }
        }
        return true;
    }
    bool ready() {
        if (fail()) return false;
        if (!begun_) return set_fail(Error::NotBegun);
        return true;
    }
    bool set_fail(Error e) {
        state_ = static_cast<uint8_t>(state_ | failbit);
        last_error_ = e;
        return false;
    }
    Transport &transport_;
    uint8_t state_;
    Error last_error_;
    bool begun_;
    bool streaming_;
};

template <typename Transport>
const uint8_t Ov5647<Transport>::kSccbAddr7;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegChipIdHigh;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegChipIdLow;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegModeSelect;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegSoftReset;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegMipiCtrl00;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegDelay;
template <typename Transport>
const uint16_t Ov5647<Transport>::kRegEnd;
template <typename Transport>
const uint8_t Ov5647<Transport>::kMipiClockLaneGate;
template <typename Transport>
const uint8_t Ov5647<Transport>::kMipiBusIdle;
template <typename Transport>
const uint8_t Ov5647<Transport>::kMipiClockLaneDisable;
template <typename Transport>
const uint8_t Ov5647<Transport>::kChipIdHigh;
template <typename Transport>
const uint8_t Ov5647<Transport>::kChipIdLow;

} // namespace camerastream

#endif // CAMERASTREAM_OV5647_H
