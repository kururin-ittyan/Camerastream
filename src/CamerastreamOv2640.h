// CamerastreamOv2640.h - OV2640 SCCB 制御バックエンド
// Version 0.5.2
// 2MP センサー OV2640 の制御面のみ。映像面 (DVP) はボード側
// レシーバか FIFO モジュール (ArduChip) の仕事で、ここでは扱わない
// (docs/FEASIBILITY.md、docs/FIFO_BACKEND.md 参照)。
//
// 輸送概念 (Transport): SCCB は I2C 互換で、8bit レジスタアドレス。
//   bool writeReg8(uint8_t reg, uint8_t value);
//   bool readReg8(uint8_t reg, uint8_t &value);
// Wirestream で実装する場合は Addr7<0x30> の Device に対して
// レジスタアドレス1バイトを前置する薄いアダプタを書く (duck typing)。
// 状態は Ov2640 側が持ち、輸送は成否だけを返す。
//
// レジスタバンク: 0xFF (BANK_SEL) で DSP バンク (0x00) と
// sensor バンク (0x01) を切り替える。同じアドレスでもバンクで
// 意味が違うため、表適用はバンク切替エントリを含めてそのまま書く。
//
// レジスタ表の番兵規約 (出典 esp_cam_sensor の規約を保持):
//   reg == kRegDelay (0x00): value を ms 単位の遅延として扱う。
//       遅延関数付き apply_table でのみ有効。遅延関数なし版に
//       渡すと、黙って飛ばさず Error::BadFormat で失敗する。
//       終端番兵は無く、件数で管理する。
//       なお sensor バンクの GAIN も 0x00 だが、同梱表に通常
//       エントリとしての 0x00 は現れないことを変換時に確認済み。
//       ユーザー表で 0x00 を通常レジスタとして書きたい場合は
//       write_reg を直接使うこと。
// 初期化モード表そのものは opt-in ヘッダ
// CamerastreamOv2640Modes.h にある (Espressif esp_cam_sensor 由来、
// Apache-2.0。docs/OV2640_INIT_TABLE.md 参照)。
// 同梱表は DVP 8bit、XCLK 20MHz 入力前提。ArduCAM-Mini モジュール
// 内蔵 XCLK の周波数は公式資料で未確認のため、実機で前提が崩れる
// 場合はクロック系エントリ (CLKRC / R_DVP_SP) の差し替えが要る
// (CamerastreamOv2640Modes.h の Ov2640ClockOverride 参照)。
#ifndef CAMERASTREAM_OV2640_H
#define CAMERASTREAM_OV2640_H

#include <stddef.h>
#include <stdint.h>

#include "Camerastream.h"

namespace camerastream {

// OV2640 専用の表エントリ型 (8bit レジスタ + 8bit 値の2バイト)。
// OV5647 の RegEntry (16bit + 8bit) とは別型で、Flash 効率を優先する。
struct Ov2640RegEntry {
    uint8_t reg;
    uint8_t value;
};

// 同梱モード表 (CamerastreamOv2640Modes.h) が実在するモードだけを
// 列挙する。いずれも DVP 8bit、XCLK 20MHz 入力前提。
// QVGA (320x240) RGB565 の完成表は出典に無いため同梱せず、
// RGB565 行統計は 240x240 表で代替する (docs/OV2640_INIT_TABLE.md)。
enum class Ov2640Mode : uint8_t {
    Dvp320x240Jpeg50fps,
    Dvp320x240Yuv422Yuyv25fps,
    Dvp240x240Rgb565Le25fps,
    Dvp640x480Rgb565Le6fps
};

struct Ov2640ModeInfo {
    uint16_t width;
    uint16_t height;
    uint8_t fps;
    PixelFormat format;
};

inline Ov2640ModeInfo ov2640_mode_info(Ov2640Mode mode) {
    Ov2640ModeInfo info = {0, 0, 0, PixelFormat::Gray8};
    switch (mode) {
        case Ov2640Mode::Dvp320x240Jpeg50fps:
            info.width = 320; info.height = 240;
            info.fps = 50; info.format = PixelFormat::Jpeg; break;
        case Ov2640Mode::Dvp320x240Yuv422Yuyv25fps:
            info.width = 320; info.height = 240;
            info.fps = 25; info.format = PixelFormat::Yuv422; break;
        case Ov2640Mode::Dvp240x240Rgb565Le25fps:
            info.width = 240; info.height = 240;
            info.fps = 25; info.format = PixelFormat::Rgb565; break;
        case Ov2640Mode::Dvp640x480Rgb565Le6fps:
            info.width = 640; info.height = 480;
            info.fps = 6; info.format = PixelFormat::Rgb565; break;
    }
    return info;
}

// モードのフレーム記述。JPEG は可変長のため row_bytes() は 0
// (ArduChip バックエンドでは長さのみ検証する既存仕様どおり)。
inline FrameDesc ov2640_mode_desc(Ov2640Mode mode) {
    const Ov2640ModeInfo info = ov2640_mode_info(mode);
    return FrameDesc(info.width, info.height, info.format);
}

namespace detail {
// RAM 上の表をそのまま読む reader (apply_table_from 用)。
struct Ov2640RegEntryArrayReader {
    const Ov2640RegEntry *entries;
    Ov2640RegEntry operator()(uint16_t index) const {
        return entries[index];
    }
};
struct Ov2640NoDelay {
    void operator()(uint8_t) const {}
};
} // namespace detail

template <typename Transport>
class Ov2640 {
public:
    static const uint8_t kSccbAddr7 = 0x30;
    static const uint8_t kRegBankSel = 0xFF;
    static const uint8_t kBankDsp = 0x00;
    static const uint8_t kBankSensor = 0x01;
    static const uint8_t kRegPid = 0x0A;       // sensor バンク
    static const uint8_t kPid = 0x26;
    // 表の番兵 (ヘッダ冒頭の規約参照)
    static const uint8_t kRegDelay = 0x00;
    // クロック系・形式系レジスタ (差し替え・確認用)
    static const uint8_t kRegClkrc = 0x11;     // sensor バンク
    static const uint8_t kRegRDvpSp = 0xD3;    // DSP バンク
    static const uint8_t kRegQs = 0x44;        // DSP バンク (JPEG 品質)
    static const uint8_t kRegImageMode = 0xDA; // DSP バンク
    static const uint8_t kRegReset = 0xE0;     // DSP バンク

    explicit Ov2640(Transport &transport)
        : transport_(transport), state_(goodbit),
          last_error_(Error::None), begun_(false) {}

    uint8_t state() const { return state_; }
    bool good() const { return state_ == goodbit; }
    bool fail() const { return (state_ & failbit) != 0; }
    explicit operator bool() const { return good(); }
    bool operator!() const { return !good(); }
    Error last_error() const { return last_error_; }
    bool begun() const { return begun_; }
    void clear() { state_ = goodbit; last_error_ = Error::None; }
    // 手順関数 (apply_mode 等) が検証失敗を sticky fail として
    // 伝播するための口。戻り値は常に false。
    bool fail_with(Error e) { return set_fail(e); }

    // チップID照合。sensor バンクへ切り替えて PID (0x0A) を読み、
    // 不一致なら設定を一切書かず IdentityMismatch で失敗する
    // (begin が書くのはバンク切替の1書き込みだけ。出典ドライバの
    // ov2640_get_sensor_id と同じ手順)。
    // 再 begin の失敗 (fail 中の呼び出し含む) では begun を落とす。
    // clear() だけで ID 再照合を迂回できないようにするためで、
    // 回復は clear() -> begin() 成功が必須。
    bool begin() {
        begun_ = false;
        if (fail()) return false;
        if (!transport_.writeReg8(kRegBankSel, kBankSensor)) {
            return set_fail(Error::Transport);
        }
        uint8_t pid = 0;
        if (!transport_.readReg8(kRegPid, pid)) {
            return set_fail(Error::Transport);
        }
        if (pid != kPid) {
            return set_fail(Error::IdentityMismatch);
        }
        begun_ = true;
        return true;
    }

    // 状態チェック付きの単発読み書き (begin 前・fail 中は触らない)。
    // バンクは呼び出し側が管理する (set_bank / 表の切替エントリ)。
    bool write_reg(uint8_t reg, uint8_t value) {
        if (!ready()) return false;
        if (!transport_.writeReg8(reg, value)) {
            return set_fail(Error::Transport);
        }
        return true;
    }
    bool read_reg(uint8_t reg, uint8_t &value) {
        if (!ready()) return false;
        if (!transport_.readReg8(reg, value)) {
            return set_fail(Error::Transport);
        }
        return true;
    }

    // バンク切替 (kBankDsp / kBankSensor 以外は BadFormat)。
    bool set_bank(uint8_t bank) {
        if (!ready()) return false;
        if (bank != kBankDsp && bank != kBankSensor) {
            return set_fail(Error::BadFormat);
        }
        return write_reg(kRegBankSel, bank);
    }
    bool write_reg_bank(uint8_t bank, uint8_t reg, uint8_t value) {
        if (!set_bank(bank)) return false;
        return write_reg(reg, value);
    }
    bool read_reg_bank(uint8_t bank, uint8_t reg, uint8_t &value) {
        if (!set_bank(bank)) return false;
        return read_reg(reg, value);
    }

    // レジスタ表の適用。途中で失敗したら即打ち切り fail
    // (失敗時点で番兵・失敗箇所の直前までは書かれている)。
    // 回復は clear() -> begin() -> モード適用からやり直すこと。
    // 表の内容の正しさは呼び出し側責任 (出典のある表を使うこと)。
    // 番兵規約はヘッダ冒頭参照。遅延番兵を含む表には
    // delay_fn 付き版を使うこと (なし版は BadFormat で失敗する)。
    bool apply_table(const Ov2640RegEntry *entries, uint16_t count) {
        if (!entries && count > 0) {
            if (!ready()) return false;
            return set_fail(Error::BadFormat);
        }
        detail::Ov2640RegEntryArrayReader reader = {entries};
        return apply_impl<false>(count, reader, detail::Ov2640NoDelay());
    }

    // delay_fn は void(uint8_t ms) 相当の呼び出し可能型
    // (Arduino なら [](uint8_t ms) { delay(ms); } 等)。
    template <typename DelayFn>
    bool apply_table(const Ov2640RegEntry *entries, uint16_t count,
                     DelayFn delay_fn) {
        if (!entries && count > 0) {
            if (!ready()) return false;
            return set_fail(Error::BadFormat);
        }
        detail::Ov2640RegEntryArrayReader reader = {entries};
        return apply_impl<true>(count, reader, delay_fn);
    }

    // reader 経由の表適用。reader は
    // Ov2640RegEntry(uint16_t index) 相当。AVR の PROGMEM 表を
    // RAM に展開せず読むための経路
    // (CamerastreamOv2640Modes.h の Ov2640TableReader 参照)。
    template <typename Reader, typename DelayFn>
    bool apply_table_from(uint16_t count, Reader reader,
                          DelayFn delay_fn) {
        return apply_impl<true>(count, reader, delay_fn);
    }
    template <typename Reader>
    bool apply_table_from(uint16_t count, Reader reader) {
        return apply_impl<false>(count, reader, detail::Ov2640NoDelay());
    }

private:
    template <bool HasDelay, typename Reader, typename DelayFn>
    bool apply_impl(uint16_t count, Reader reader, DelayFn delay_fn) {
        if (!ready()) return false;
        for (uint16_t i = 0; i < count; ++i) {
            const Ov2640RegEntry entry = reader(i);
            if (entry.reg == kRegDelay) {
                if (!HasDelay) return set_fail(Error::BadFormat);
                delay_fn(entry.value);
                continue;
            }
            if (!transport_.writeReg8(entry.reg, entry.value)) {
                return set_fail(Error::Transport);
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
};

template <typename Transport>
const uint8_t Ov2640<Transport>::kSccbAddr7;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegBankSel;
template <typename Transport>
const uint8_t Ov2640<Transport>::kBankDsp;
template <typename Transport>
const uint8_t Ov2640<Transport>::kBankSensor;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegPid;
template <typename Transport>
const uint8_t Ov2640<Transport>::kPid;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegDelay;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegClkrc;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegRDvpSp;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegQs;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegImageMode;
template <typename Transport>
const uint8_t Ov2640<Transport>::kRegReset;

} // namespace camerastream

#endif // CAMERASTREAM_OV2640_H
