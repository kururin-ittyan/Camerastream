// CamerastreamArduChip.h - ArduChip FIFO モジュール制御バックエンド
// Version 0.5.2 (opt-in)
// ArduCAM-Mini 系 (Mini-2MP = OV2640、Mini-5MP Plus =
// OV5642 / OV5640) の ArduChip を SPI で制御し、フレーム FIFO から
// 行単位・チャンク単位で読み出す層。設計は docs/FIFO_BACKEND.md。
//
// 層分離: 本ヘッダはセンサー初期化表を持たない。解像度・形式
// (JPEG / RGB565 / YUV422 等) の設定は SCCB 側 (センサーバック
// エンドかユーザー表) の責務で、本層は利用者が渡す FrameDesc と
// FIFO 長の整合だけを検証する。JPEG は素通しのみで、行統計には
// センサーを RGB565 / YUV422 等の固定長形式に設定する必要がある。
//
// SPI Transport 概念 (duck typing、CS 制御は Transport 側):
//   bool writeReg(uint8_t reg, uint8_t value);
//       // コマンド (0x80 | reg) + データの2バイト、CS はこの間だけ
//   bool readReg(uint8_t reg, uint8_t &value);
//       // コマンド (reg) + ダミーバイト、2バイト目で値が返る
//   bool burstBegin();
//       // CS アサート + バースト読みコマンド 0x3C。CS は保持する
//   bool burstRead(uint8_t *buf, uint16_t len);
//       // CS 保持のまま len バイト連続読み
//   void burstEnd();  // CS デアサート
// Arduino SPI 向け実装は CamerastreamArduChipArduinoSpi.h (opt-in)。
// 状態 (good/fail sticky、Error) は本層が持ち、輸送は成否だけを返す。
//
// レジスタ・ビット定義は ArduCAM 公式ドキュメント
// (docs.arducam.com の Arducam Chip ページ) を出典とする
// ハードウェア事実で、公式ライブラリのコードは複製していない。
// 「要実機確認」の項目 (FIFO 長最上位バイトのマスク、GPIO_DIR の
// ビット、VSYNC 極性ビット、FIFO 容量の実値等) は Traits の定数
// として外から差し替え可能にし、既定値は公称値に留める。
// 実機確認が済むまで、既定値を確定仕様として扱わないこと。
#ifndef CAMERASTREAM_ARDUCHIP_H
#define CAMERASTREAM_ARDUCHIP_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "Camerastream.h"

namespace camerastream {

// モジュール世代差を受ける Traits。容量・ダミー有無の既定値は
// 公称値であり要実機確認 (docs/FIFO_BACKEND.md 2.3 / 8節)。
struct ArduChipMini2MpTraits {
    static const uint32_t kFifoCapacity = 384UL * 1024;
    static const bool kBurstDummyByte = true;   // 先頭ダミーあり
    static const bool kMultipleCapture = false;
    static const bool kRewind = true;
    static const bool kLowPower = true;
    // FIFO 長最上位バイト (0x44) の有効マスク。要実機確認。
    static const uint8_t kFifoLengthHighMask = 0x7F;
    // センサー電源制御ビット。PWDN / LDO は公式ページ記載。
    // GPIO_DIR のビットは未確認のため既定では触らない (0)。
    // 実機で確認できたら方向ビットのマスクを設定すること。
    static const uint8_t kSensorPwdnBit = 0x02;
    static const uint8_t kLdoEnableBit = 0x04;
    static const uint8_t kSensorPowerDirMask = 0x00;
    // TIM レジスタの VSYNC 極性ビットは値未確認のため既定では
    // 触らない (マスク 0)。マスクを非 0 に差し替えると begin() が
    // TEST1 疎通確認の後に TIM の該当ビットへ Value を適用する
    // (他ビットは保持、Value のマスク外ビットは無視)。
    static const uint8_t kVsyncPolarityMask = 0x00;
    static const uint8_t kVsyncPolarityValue = 0x00;
};

struct ArduChipMini5MpPlusTraits {
    static const uint32_t kFifoCapacity = 8UL * 1024 * 1024;
    static const bool kBurstDummyByte = false;  // 先頭ダミーなし
    static const bool kMultipleCapture = true;
    static const bool kRewind = true;
    static const bool kLowPower = true;
    // 容量 8MiB を表現するには最上位バイト全ビットが要る
    // (0x7F だと最大 0x7FFFFF で容量と矛盾し長さが切り捨てられる)。
    // 実機の有効ビット数は要実機確認。
    static const uint8_t kFifoLengthHighMask = 0xFF;
    static const uint8_t kSensorPwdnBit = 0x02;
    static const uint8_t kLdoEnableBit = 0x04;
    static const uint8_t kSensorPowerDirMask = 0x00;  // 要実機確認
    // VSYNC 極性: 既定マスク 0 = 触らない。非 0 なら begin() で
    // TIM へ適用する (Mini2MpTraits の注記参照)。要実機確認。
    static const uint8_t kVsyncPolarityMask = 0x00;
    static const uint8_t kVsyncPolarityValue = 0x00;
};

// キャプチャ状態機械の相。state() の good/fail ビットとは別物。
enum class ArduChipPhase : uint8_t {
    NotBegun,
    Idle,
    Capturing,
    Ready,
    Reading
};

template <typename SpiTransport,
          typename Traits = ArduChipMini2MpTraits>
class ArduChip {
public:
    // レジスタアドレス (公式ドキュメント記載)
    static const uint8_t kRegTest1 = 0x00;
    static const uint8_t kRegFrames = 0x01;
    static const uint8_t kRegTim = 0x03;
    static const uint8_t kRegFifo = 0x04;
    static const uint8_t kRegGpioDir = 0x05;
    static const uint8_t kRegGpio = 0x06;
    static const uint8_t kRegTrig = 0x41;
    static const uint8_t kRegFifoSize1 = 0x42;
    static const uint8_t kRegFifoSize2 = 0x43;
    static const uint8_t kRegFifoSize3 = 0x44;
    // ビット定義 (確認済み分のみ。docs/FIFO_BACKEND.md 2.2)
    static const uint8_t kFifoFlagClear = 0x01;
    static const uint8_t kFifoCaptureStart = 0x02;
    static const uint8_t kFifoReadPtrReset = 0x10;
    static const uint8_t kFifoWritePtrReset = 0x20;
    static const uint8_t kTimLowPower = 0x40;
    static const uint8_t kTrigCapDone = 0x08;
    static const uint8_t kTrigCapDoneClear = 0x01;
    static const uint8_t kTestPattern = 0x55;

    explicit ArduChip(SpiTransport &spi)
        : spi_(spi), state_(goodbit), last_error_(Error::None),
          phase_(ArduChipPhase::NotBegun), desc_(), fifo_length_(0),
          remaining_(0), next_row_(0), recovery_required_(false),
          row_position_valid_(true), capture_frames_(1) {}

    uint8_t state() const { return state_; }
    bool good() const { return state_ == goodbit; }
    bool fail() const { return (state_ & failbit) != 0; }
    explicit operator bool() const { return good(); }
    bool operator!() const { return !good(); }
    Error last_error() const { return last_error_; }
    bool begun() const { return phase_ != ArduChipPhase::NotBegun; }
    ArduChipPhase phase() const { return phase_; }
    // capture_done 成功後に有効。長さ異常時は読み取った生値を返す
    // (診断用。検証を通った長さかどうかは good() で判断すること)。
    uint32_t fifo_length() const { return fifo_length_; }
    uint32_t remaining() const { return remaining_; }
    const FrameDesc &desc() const { return desc_; }

    // 状態のみリセットする。フレーム保持中 (Capturing / Ready /
    // Reading) の失敗後の回復は clear() -> flush() の明示操作で、
    // flush() を通るまで他操作は輸送に触れず失敗する (失敗時点で
    // FIFO 読み位置が保証できないため)。未初期化時・Idle での
    // 失敗は clear() のみで回復する (未初期化なら次に begin())。
    void clear() { state_ = goodbit; last_error_ = Error::None; }

    // TEST1 へ既知パターンを書いて読み戻す疎通確認。
    // 不一致は IdentityMismatch で、以降は書かない (sticky)。
    // 未初期化時と Idle でのみ可 (再確認にも使える)。
    // Idle での再 begin が失敗したら NotBegun へ落とす。clear()
    // だけで疎通再確認を迂回して設定書き込み・キャプチャ開始に
    // 進めないようにするためで、回復は clear() -> begin() 成功が
    // 必須 (フレーム保持中の begin 呼び出しは従来どおり Capture
    // 失敗で、回復は clear() -> flush())。
    // Traits の VSYNC 極性マスクが非 0 なら、疎通確認後に TIM の
    // 該当ビットへ適用する (既定マスク 0 では TIM に触らない)。
    bool begin() {
        if (phase_ != ArduChipPhase::NotBegun &&
            phase_ != ArduChipPhase::Idle) {
            if (fail()) return false;
            return set_fail(Error::Capture);
        }
        phase_ = ArduChipPhase::NotBegun;
        if (fail()) return false;
        if (!spi_.writeReg(kRegTest1, kTestPattern)) {
            return set_fail(Error::Transport);
        }
        uint8_t value = 0;
        if (!spi_.readReg(kRegTest1, value)) {
            return set_fail(Error::Transport);
        }
        if (value != kTestPattern) {
            return set_fail(Error::IdentityMismatch);
        }
        if (Traits::kVsyncPolarityMask != 0 &&
            !modify_reg(kRegTim, Traits::kVsyncPolarityMask,
                        Traits::kVsyncPolarityValue)) {
            return false;  // modify_reg が Transport で fail 済み
        }
        phase_ = ArduChipPhase::Idle;
        fifo_length_ = 0;
        remaining_ = 0;
        next_row_ = 0;
        recovery_required_ = false;
        row_position_valid_ = true;
        return true;
    }

    // FIFO フラグクリア + CAP_DONE フラグクリアで Idle へ戻す。
    // キャプチャ中・読み出し途中の破棄と、失敗後の回復経路を兼ねる。
    bool flush() {
        if (fail()) return false;
        if (!begun()) return set_fail(Error::NotBegun);
        if (!spi_.writeReg(kRegFifo, kFifoFlagClear) ||
            !spi_.writeReg(kRegTrig, kTrigCapDoneClear)) {
            return set_fail(Error::Transport);
        }
        phase_ = ArduChipPhase::Idle;
        fifo_length_ = 0;
        remaining_ = 0;
        next_row_ = 0;
        recovery_required_ = false;
        row_position_valid_ = true;
        last_error_ = Error::None;
        return true;
    }

    // 状態チェック付きの単発読み書き (Idle のみ)。
    // 要実機確認ビット (VSYNC 極性等) を利用者が触るための口。
    // reg は 0x00..0x7F のみ (bit7 は読み書き方向ビットのため、
    // 0x80 以上を渡すと輸送側でマスクされ別レジスタを叩く)。
    // FIFO / TRIG 等の制御レジスタも書けるため、状態機械と実機が
    // 乖離しないよう利用者が注意すること。
    bool write_reg(uint8_t reg, uint8_t value) {
        if (!ready_idle()) return false;
        if (reg > 0x7F) return set_fail(Error::BadFormat);
        if (!spi_.writeReg(reg, value)) {
            return set_fail(Error::Transport);
        }
        return true;
    }
    bool read_reg(uint8_t reg, uint8_t &value) {
        if (!ready_idle()) return false;
        if (reg > 0x7F) return set_fail(Error::BadFormat);
        if (!spi_.readReg(reg, value)) {
            return set_fail(Error::Transport);
        }
        return true;
    }

    // 複数枚キャプチャ枚数 (FRAMES レジスタ bit2:0、7 で連続)。
    // Traits が複数枚非対応のモジュールで 2 以上は BadFormat。
    // 注意: キャプチャ処理 (capture_start 以降) は単フレーム前提。
    // 2 以上 (7=連続含む) を設定した状態で capture_start すると
    // BadFormat で失敗する (複数枚の読み出しは未統合)。
    bool set_capture_frames(uint8_t frames) {
        if (!ready_idle()) return false;
        if (frames == 0 || frames > 7 ||
            (frames > 1 && !Traits::kMultipleCapture)) {
            return set_fail(Error::BadFormat);
        }
        if (!spi_.writeReg(kRegFrames, frames)) {
            return set_fail(Error::Transport);
        }
        capture_frames_ = frames;
        return true;
    }

    // 低電力モード (TIM bit6)。復帰時にセンサー設定が失われる
    // モジュールがあるため、再初期化は利用者責務 (層分離)。
    bool set_low_power(bool on) {
        if (!ready_idle()) return false;
        if (!Traits::kLowPower) return set_fail(Error::BadFormat);
        return modify_reg(kRegTim, kTimLowPower,
                          on ? kTimLowPower : uint8_t(0));
    }

    // センサー電源 (GPIO の PWDN / LDO ビット)。
    // on: PWDN クリア + LDO セット、off: PWDN セット + LDO クリア。
    // 世代で割り当てが違う可能性があるためビットは Traits で
    // 差し替え可能。GPIO_DIR はマスクが 0 でない場合のみ触る。
    bool set_sensor_power(bool on) {
        if (!ready_idle()) return false;
        const uint8_t mask = static_cast<uint8_t>(
            Traits::kSensorPwdnBit | Traits::kLdoEnableBit);
        if (mask == 0) return set_fail(Error::BadFormat);
        if (Traits::kSensorPowerDirMask != 0) {
            if (!modify_reg(kRegGpioDir, Traits::kSensorPowerDirMask,
                            Traits::kSensorPowerDirMask)) {
                return false;
            }
        }
        const uint8_t value = on ? Traits::kLdoEnableBit
                                 : Traits::kSensorPwdnBit;
        return modify_reg(kRegGpio, mask, value);
    }

    // キャプチャ開始 (flush + フラグクリア込み)。非ブロッキング。
    // desc はセンサー側で設定済みの形式・寸法。固定長形式では
    // frame_bytes() が FIFO 容量以下であること、JPEG では
    // 長さのみを完了時に検証する。Raw10 は行バイト数が形式依存で
    // 検証できないため BadFormat (素通しは JPEG 形式で扱うこと)。
    bool capture_start(const FrameDesc &desc) {
        if (!ready_idle()) return false;
        if (capture_frames_ != 1) return set_fail(Error::BadFormat);
        if (!desc.valid() || desc.format == PixelFormat::Raw10) {
            return set_fail(Error::BadFormat);
        }
        if (desc.format != PixelFormat::Jpeg &&
            (desc.row_bytes() == 0 || desc.row_bytes() > 0xFFFFu ||
             desc.frame_bytes() > Traits::kFifoCapacity)) {
            return set_fail(Error::BadFormat);
        }
        if (!spi_.writeReg(kRegFifo, kFifoFlagClear) ||
            !spi_.writeReg(kRegTrig, kTrigCapDoneClear) ||
            !spi_.writeReg(kRegFifo, kFifoCaptureStart)) {
            return set_fail(Error::Transport);
        }
        desc_ = desc;
        fifo_length_ = 0;
        remaining_ = 0;
        next_row_ = 0;
        row_position_valid_ = true;
        phase_ = ArduChipPhase::Capturing;
        return true;
    }

    // CAP_DONE ポーリング。完了で true (長さ取得・検証済み、Ready)、
    // 未完了で false (fail にはしない)。輸送失敗と長さ異常のみ fail。
    bool capture_done() {
        if (fail()) return false;
        if (!begun()) return set_fail(Error::NotBegun);
        if (recovery_required_) {
            // 回復 (clear -> flush) 前の操作。fail には戻さず、
            // そのまま flush() へ進めるようにする。
            last_error_ = Error::Capture;
            return false;
        }
        if (phase_ == ArduChipPhase::Ready ||
            phase_ == ArduChipPhase::Reading) {
            return true;
        }
        if (phase_ != ArduChipPhase::Capturing) {
            return set_fail(Error::Capture);
        }
        uint8_t trig = 0;
        if (!spi_.readReg(kRegTrig, trig)) {
            return set_fail(Error::Transport);
        }
        if ((trig & kTrigCapDone) == 0) return false;  // 未完了
        uint8_t size1 = 0, size2 = 0, size3 = 0;
        if (!spi_.readReg(kRegFifoSize1, size1) ||
            !spi_.readReg(kRegFifoSize2, size2) ||
            !spi_.readReg(kRegFifoSize3, size3) ||
            !spi_.writeReg(kRegTrig, kTrigCapDoneClear)) {
            return set_fail(Error::Transport);
        }
        fifo_length_ = static_cast<uint32_t>(size1) |
                       (static_cast<uint32_t>(size2) << 8) |
                       (static_cast<uint32_t>(
                            size3 & Traits::kFifoLengthHighMask)
                        << 16);
        if (!length_valid()) return set_fail(Error::Capture);
        remaining_ = fifo_length_;
        next_row_ = 0;
        row_position_valid_ = true;
        phase_ = ArduChipPhase::Ready;
        return true;
    }

    // ブロッキング完了待ち (opt-in)。now_ms は uint32_t() 相当
    // (Arduino なら millis)、delay_ms は void(uint32_t) 相当。
    // タイムアウトは Error::Capture で fail し、回復は
    // clear() -> flush()。
    template <typename NowFn, typename DelayFn>
    bool capture_wait(uint32_t timeout_ms, NowFn now_ms,
                      DelayFn delay_ms) {
        if (fail() || recovery_required_) {
            if (!fail()) last_error_ = Error::Capture;
            return false;
        }
        const uint32_t start = now_ms();
        for (;;) {
            if (capture_done()) return true;
            if (fail()) return false;
            if (static_cast<uint32_t>(now_ms() - start) >= timeout_ms) {
                return set_fail(Error::Capture);
            }
            delay_ms(1);
        }
    }

    // 行読み出し (方式B: 行ごとにバースト再開し、行バッファへ
    // 吸って CS を解放する)。順序読み前提で、y の飛び・逆行と
    // read_burst との混在は Error::Capture。len は
    // desc.row_bytes() 以上必要。JPEG では使えない (read_burst /
    // read_to を使うこと)。読み切りで自動的に Idle へ戻る。
    bool read_row(uint16_t y, uint8_t *buf, uint16_t len) {
        if (!ready_reading()) return false;
        if (desc_.format == PixelFormat::Jpeg || !buf ||
            len < desc_.row_bytes()) {
            return set_fail(Error::BadFormat);
        }
        if (!row_position_valid_ || y != next_row_ ||
            desc_.row_bytes() > remaining_) {
            return set_fail(Error::Capture);
        }
        const uint16_t row_len =
            static_cast<uint16_t>(desc_.row_bytes());
        if (!burst_read_exact(buf, row_len)) return false;
        remaining_ -= row_len;
        ++next_row_;
        phase_ = remaining_ ? ArduChipPhase::Reading
                            : ArduChipPhase::Idle;
        return true;
    }

    // 任意長チャンク読み出し (JPEG 素通し用)。残りが len 未満なら
    // 残りだけ読み、実際に読めた数を read_out に返す。
    // read_row と混在させると行位置が保証できないため、
    // 以後の read_row は rewind() まで失敗する。
    bool read_burst(uint8_t *buf, uint16_t len, uint16_t &read_out) {
        read_out = 0;
        if (!ready_reading()) return false;
        if (!buf || len == 0) return set_fail(Error::BadFormat);
        const uint16_t n = static_cast<uint16_t>(
            remaining_ < len ? remaining_ : len);
        if (!burst_read_exact(buf, n)) return false;
        read_out = n;
        remaining_ -= n;
        row_position_valid_ = false;  // 行位置不明 (rewind で復帰)
        phase_ = remaining_ ? ArduChipPhase::Reading
                            : ArduChipPhase::Idle;
        return true;
    }

    // コールバック sink 方式の読み切り。sink は
    // bool(const uint8_t *buf, uint16_t len) 相当で、false を
    // 返すと Error::SinkRejected で打ち切る (残りは flush で破棄)。
    template <typename Sink>
    bool read_to(Sink &sink, uint8_t *chunk_buf, uint16_t chunk_len) {
        if (!ready_reading()) return false;
        if (!chunk_buf || chunk_len == 0) {
            return set_fail(Error::BadFormat);
        }
        while (remaining_ > 0) {
            uint16_t read_out = 0;
            if (!read_burst(chunk_buf, chunk_len, read_out)) {
                return false;
            }
            if (!sink(chunk_buf, read_out)) {
                return set_fail(Error::SinkRejected);
            }
        }
        return true;
    }

    // 読みポインタ巻き戻し。Ready / Reading でのみ可で、
    // 先頭から読み直せる状態 (Ready) に戻す。
    bool rewind() {
        if (!ready_reading()) return false;
        if (!Traits::kRewind) return set_fail(Error::BadFormat);
        if (!spi_.writeReg(kRegFifo, kFifoReadPtrReset)) {
            return set_fail(Error::Transport);
        }
        remaining_ = fifo_length_;
        next_row_ = 0;
        row_position_valid_ = true;
        phase_ = ArduChipPhase::Ready;
        return true;
    }

private:
    bool set_fail(Error e) {
        state_ = static_cast<uint8_t>(state_ | failbit);
        last_error_ = e;
        // flush 回復を要求するのはフレーム保持中の失敗のみ。
        // 未初期化・Idle の失敗は clear() のみで回復できる
        // (flush は未初期化では使えず、要求すると罠になる)。
        if (phase_ == ArduChipPhase::Capturing ||
            phase_ == ArduChipPhase::Ready ||
            phase_ == ArduChipPhase::Reading) {
            recovery_required_ = true;
        }
        return false;
    }
    // Idle でのみ許可する操作の前段チェック。
    bool ready_idle() {
        if (fail()) return false;
        if (!begun()) return set_fail(Error::NotBegun);
        if (recovery_required_) {
            last_error_ = Error::Capture;
            return false;
        }
        if (phase_ != ArduChipPhase::Idle) {
            return set_fail(Error::Capture);
        }
        return true;
    }
    // Ready / Reading でのみ許可する読み出しの前段チェック。
    bool ready_reading() {
        if (fail()) return false;
        if (!begun()) return set_fail(Error::NotBegun);
        if (recovery_required_) {
            last_error_ = Error::Capture;
            return false;
        }
        if (phase_ != ArduChipPhase::Ready &&
            phase_ != ArduChipPhase::Reading) {
            return set_fail(Error::Capture);
        }
        return true;
    }
    bool length_valid() const {
        if (fifo_length_ == 0 ||
            fifo_length_ > Traits::kFifoCapacity) {
            return false;
        }
        if (desc_.format == PixelFormat::Jpeg) return true;
        return fifo_length_ == desc_.frame_bytes();
    }
    // 読み取り・変更・書き戻し (他ビットを保持する)。
    bool modify_reg(uint8_t reg, uint8_t mask, uint8_t value) {
        uint8_t current = 0;
        if (!spi_.readReg(reg, current)) {
            return set_fail(Error::Transport);
        }
        const uint8_t next = static_cast<uint8_t>(
            (current & static_cast<uint8_t>(~mask)) | (value & mask));
        if (!spi_.writeReg(reg, next)) {
            return set_fail(Error::Transport);
        }
        return true;
    }
    // バースト読みでちょうど len バイト読む。先頭ダミー世代では
    // トランザクション先頭の1バイト (初回はダミー、再開時は
    // 前回最終バイトの再送) を読み捨てる。要実機確認。
    bool burst_read_exact(uint8_t *buf, uint16_t len) {
        if (!spi_.burstBegin()) return set_fail(Error::Transport);
        bool ok = true;
        if (Traits::kBurstDummyByte) {
            uint8_t dummy = 0;
            ok = spi_.burstRead(&dummy, 1);
        }
        if (ok) ok = spi_.burstRead(buf, len);
        spi_.burstEnd();
        if (!ok) return set_fail(Error::Transport);
        return true;
    }

    SpiTransport &spi_;
    uint8_t state_;
    Error last_error_;
    ArduChipPhase phase_;
    FrameDesc desc_;
    uint32_t fifo_length_;
    uint32_t remaining_;
    uint16_t next_row_;
    bool recovery_required_;
    bool row_position_valid_;
    uint8_t capture_frames_;
};

template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegTest1;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegFrames;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegTim;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegFifo;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegGpioDir;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegGpio;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegTrig;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegFifoSize1;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegFifoSize2;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kRegFifoSize3;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kFifoFlagClear;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kFifoCaptureStart;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kFifoReadPtrReset;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kFifoWritePtrReset;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kTimLowPower;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kTrigCapDone;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kTrigCapDoneClear;
template <typename SpiTransport, typename Traits>
const uint8_t ArduChip<SpiTransport, Traits>::kTestPattern;

// コアのキャプチャ概念 (begin_frame / read_row / end_frame) への
// 薄いアダプタ。begin_frame は capture_start + 完了待ちまで行う
// ブロッキング形で、Camera::capture_to と組み合わせる。
// 非ブロッキングに回したい場合は ArduChip を直接使い、
// capture_start / capture_done でポーリングしてから
// read_row / read_to で読むこと (アダプタは経由しない)。
//
// JPEG の場合: desc は形式 Jpeg で渡し、chunk_len がチャンク長。
// begin_frame が返す desc は width = chunk_len、
// height = チャンク数に書き換わる (コアの JPEG 素通し意味論)。
// 最終チャンクの実バイト数は last_chunk_bytes() で取得でき
// (sink 内でも capture_to 完了後でも可)、バッファの残りは
// 0 で埋める。Camera へ渡す row_buf_len は chunk_len 以上。
template <typename SpiTransport, typename Traits, typename NowFn,
          typename DelayFn>
class ArduChipCapture {
public:
    ArduChipCapture(ArduChip<SpiTransport, Traits> &chip,
                    const FrameDesc &desc, uint32_t timeout_ms,
                    NowFn now_ms, DelayFn delay_ms,
                    uint16_t chunk_len = 0)
        : chip_(chip), desc_(desc), timeout_ms_(timeout_ms),
          now_ms_(now_ms), delay_ms_(delay_ms),
          chunk_len_(chunk_len), last_chunk_bytes_(0) {}

    bool begin_frame(FrameDesc &desc) {
        last_chunk_bytes_ = 0;
        if (desc_.format == PixelFormat::Jpeg && chunk_len_ == 0) {
            return false;
        }
        // chip が失敗状態なら先に回復してから同じ呼び出しで続行する
        // (回復した上で1回無駄に失敗させない)。
        if (chip_.fail()) chip_.clear();
        if (chip_.begun() && chip_.phase() != ArduChipPhase::Idle) {
            chip_.flush();
        }
        if (!chip_.capture_start(desc_) ||
            !chip_.capture_wait(timeout_ms_, now_ms_, delay_ms_)) {
            // Camera は begin_frame 失敗時に end_frame を呼ばないため、
            // ここで破棄して Idle へ戻しておく。
            if (chip_.fail()) chip_.clear();
            if (chip_.begun()) chip_.flush();
            return false;
        }
        if (desc_.format == PixelFormat::Jpeg) {
            const uint32_t chunks =
                (chip_.fifo_length() + chunk_len_ - 1) / chunk_len_;
            if (chunks > 0xFFFFu) {
                chip_.flush();
                return false;
            }
            desc = FrameDesc(chunk_len_,
                             static_cast<uint16_t>(chunks),
                             PixelFormat::Jpeg);
        } else {
            desc = desc_;
        }
        return true;
    }

    bool read_row(uint16_t y, uint8_t *buf, uint16_t len) {
        if (desc_.format != PixelFormat::Jpeg) {
            return chip_.read_row(y, buf, len);
        }
        if (!buf || len < chunk_len_) return false;
        uint16_t read_out = 0;
        if (!chip_.read_burst(buf, chunk_len_, read_out)) {
            return false;
        }
        last_chunk_bytes_ = read_out;
        if (read_out < chunk_len_) {
            memset(buf + read_out, 0, chunk_len_ - read_out);
        }
        (void)y;
        return true;
    }

    // last_chunk_bytes_ は end_frame では消さない (Camera::capture_to
    // 完了後にも最終チャンク実バイト数を読めるように。次の
    // begin_frame でリセットする)。sink 内でアダプタ参照から
    // 読めば、そのチャンクの実バイト数が得られる。
    void end_frame() {
        if (!chip_.begun()) return;
        if (chip_.phase() == ArduChipPhase::Idle && chip_.good()) {
            return;  // 読み切り済み
        }
        if (chip_.fail()) chip_.clear();
        chip_.flush();
    }

    uint16_t last_chunk_bytes() const { return last_chunk_bytes_; }
    ArduChip<SpiTransport, Traits> &chip() { return chip_; }

private:
    ArduChip<SpiTransport, Traits> &chip_;
    FrameDesc desc_;
    uint32_t timeout_ms_;
    NowFn now_ms_;
    DelayFn delay_ms_;
    uint16_t chunk_len_;
    uint16_t last_chunk_bytes_;
};

// ラムダ等の関数型を書かずにアダプタを作るための生成関数。
template <typename SpiTransport, typename Traits, typename NowFn,
          typename DelayFn>
ArduChipCapture<SpiTransport, Traits, NowFn, DelayFn>
make_arduchip_capture(ArduChip<SpiTransport, Traits> &chip,
                      const FrameDesc &desc, uint32_t timeout_ms,
                      NowFn now_ms, DelayFn delay_ms,
                      uint16_t chunk_len = 0) {
    return ArduChipCapture<SpiTransport, Traits, NowFn, DelayFn>(
        chip, desc, timeout_ms, now_ms, delay_ms, chunk_len);
}

} // namespace camerastream

#endif // CAMERASTREAM_ARDUCHIP_H
