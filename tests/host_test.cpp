// Camerastream ホストテスト (検証層①)
// モック行供給・モック SCCB / SPI 輸送でコアと各バックエンドを検証する。
#include <stdio.h>
#include <string.h>

#include "../src/Camerastream.h"
#include "../src/CamerastreamOv5647.h"
#include "../src/CamerastreamOv5647Modes.h"
#include "../src/CamerastreamOv2640.h"
#include "../src/CamerastreamOv2640Modes.h"
#include "../src/CamerastreamArduChip.h"

static int g_checks = 0;
static int g_failures = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        ++g_checks;                                                     \
        if (!(cond)) {                                                  \
            ++g_failures;                                               \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
        }                                                               \
    } while (0)

using namespace camerastream;

// ---- モックキャプチャ: グラデーション Gray8 8x4 ----
struct MockCapture {
    FrameDesc desc;
    bool fail_begin;
    int fail_row;  // この行で失敗 (-1 で失敗なし)
    int end_count;
    MockCapture()
        : desc(8, 4, PixelFormat::Gray8), fail_begin(false),
          fail_row(-1), end_count(0) {}
    bool begin_frame(FrameDesc &d) {
        if (fail_begin) return false;
        d = desc;
        return true;
    }
    bool read_row(uint16_t y, uint8_t *buf, uint16_t len) {
        if (static_cast<int>(y) == fail_row) return false;
        if (len < desc.row_bytes()) return false;
        for (uint16_t x = 0; x < desc.width; ++x) {
            buf[x] = static_cast<uint8_t>(y * 32 + x * 4);
        }
        return true;
    }
    void end_frame() { ++end_count; }
};

struct CountingSink {
    int rows;
    uint32_t sum;
    CountingSink() : rows(0), sum(0) {}
    bool on_row(uint16_t, const uint8_t *row, const FrameDesc &desc) {
        ++rows;
        for (uint32_t i = 0; i < desc.row_bytes(); ++i) sum += row[i];
        return true;
    }
};

struct RejectSink {
    bool on_row(uint16_t y, const uint8_t *, const FrameDesc &) {
        return y < 2;
    }
};

// ---- モック SCCB 輸送 (書き込み列記録 + レジスタ読み戻し) ----
struct MockSccb {
    uint8_t id_hi;
    uint8_t id_lo;
    bool fail_read;
    bool fail_write;
    int write_count;
    uint16_t last_reg;
    uint8_t last_val;
    uint16_t log_reg[512];
    uint8_t log_val[512];
    uint16_t store_reg[256];
    uint8_t store_val[256];
    int stored;
    MockSccb()
        : id_hi(0x56), id_lo(0x47), fail_read(false), fail_write(false),
          write_count(0), last_reg(0), last_val(0), stored(0) {}
    bool readReg16(uint16_t reg, uint8_t &value) {
        if (fail_read) return false;
        if (reg == 0x300A) { value = id_hi; return true; }
        if (reg == 0x300B) { value = id_lo; return true; }
        for (int i = 0; i < stored; ++i) {
            if (store_reg[i] == reg) { value = store_val[i]; return true; }
        }
        value = 0;
        return true;
    }
    bool writeReg16(uint16_t reg, uint8_t value) {
        if (fail_write) return false;
        if (write_count < 512) {
            log_reg[write_count] = reg;
            log_val[write_count] = value;
        }
        ++write_count;
        last_reg = reg;
        last_val = value;
        for (int i = 0; i < stored; ++i) {
            if (store_reg[i] == reg) { store_val[i] = value; return true; }
        }
        if (stored < 256) {
            store_reg[stored] = reg;
            store_val[stored] = value;
            ++stored;
        }
        return true;
    }
};

// delay_fn は値渡しされるため、記録先はポインタで共有する
struct DelayRecorder {
    int *count;
    uint8_t *last_ms;
    void operator()(uint8_t ms) const {
        ++(*count);
        *last_ms = ms;
    }
};


// ---- モック SCCB 輸送 8bit 版 (OV2640 用、書き込み列記録) ----
struct MockSccb8 {
    uint8_t pid;
    bool fail_read;
    bool fail_write;
    int write_count;
    uint8_t last_reg;
    uint8_t last_val;
    uint8_t log_reg[512];
    uint8_t log_val[512];
    MockSccb8()
        : pid(0x26), fail_read(false), fail_write(false),
          write_count(0), last_reg(0), last_val(0) {}
    bool readReg8(uint8_t reg, uint8_t &value) {
        if (fail_read) return false;
        value = (reg == 0x0A) ? pid : 0;
        return true;
    }
    bool writeReg8(uint8_t reg, uint8_t value) {
        if (fail_write) return false;
        if (write_count < 512) {
            log_reg[write_count] = reg;
            log_val[write_count] = value;
        }
        ++write_count;
        last_reg = reg;
        last_val = value;
        return true;
    }
};

struct DelayListRecorder {
    int *count;
    uint8_t *log;
    void operator()(uint8_t ms) const {
        log[*count] = ms;
        ++(*count);
    }
};

// ---- モック ArduChip SPI 輸送 (レジスタ + FIFO データ) ----
struct MockArduSpi {
    uint8_t regs[128];
    int op_count;
    int write_count;
    uint8_t log_reg[256];
    uint8_t log_val[256];
    bool test1_wrong;
    bool fail_write;
    bool fail_read;
    bool fail_burst;
    const uint8_t *fifo_data;
    uint32_t fifo_data_len;
    uint32_t fifo_pos;
    uint32_t report_len;      // FIFO 長レジスタが返す値
    int polls_before_done;    // CAP_DONE までの TRIG 読み回数
    int trig_reads;
    bool capturing;
    bool dummy;               // バースト先頭ダミーバイト世代か
    bool burst_active;
    bool burst_first;
    int burst_begin_count;
    int burst_end_count;
    MockArduSpi()
        : op_count(0), write_count(0), test1_wrong(false),
          fail_write(false), fail_read(false), fail_burst(false),
          fifo_data(0), fifo_data_len(0), fifo_pos(0), report_len(0),
          polls_before_done(0), trig_reads(0), capturing(false),
          dummy(true), burst_active(false), burst_first(false),
          burst_begin_count(0), burst_end_count(0) {
        memset(regs, 0, sizeof(regs));
    }
    bool writeReg(uint8_t reg, uint8_t value) {
        ++op_count;
        if (fail_write) return false;
        if (write_count < 256) {
            log_reg[write_count] = reg;
            log_val[write_count] = value;
        }
        ++write_count;
        regs[reg & 0x7F] = value;
        if (reg == 0x04 && (value & 0x02)) {  // キャプチャ開始
            capturing = true;
            trig_reads = 0;
            fifo_pos = 0;
        }
        if (reg == 0x04 && (value & 0x10)) fifo_pos = 0;  // 巻き戻し
        if (reg == 0x41 && (value & 0x01)) capturing = false;
        return true;
    }
    bool readReg(uint8_t reg, uint8_t &value) {
        ++op_count;
        if (fail_read) return false;
        if (reg == 0x00 && test1_wrong) { value = 0x00; return true; }
        if (reg == 0x41) {
            ++trig_reads;
            value = (capturing && trig_reads > polls_before_done)
                        ? 0x08 : 0x00;
            return true;
        }
        if (reg == 0x42) { value = report_len & 0xFF; return true; }
        if (reg == 0x43) {
            value = (report_len >> 8) & 0xFF;
            return true;
        }
        if (reg == 0x44) {
            value = (report_len >> 16) & 0xFF;
            return true;
        }
        value = regs[reg & 0x7F];
        return true;
    }
    bool burstBegin() {
        ++op_count;
        ++burst_begin_count;
        burst_active = true;
        burst_first = true;
        return true;
    }
    bool burstRead(uint8_t *buf, uint16_t len) {
        ++op_count;
        if (fail_burst) return false;
        for (uint16_t i = 0; i < len; ++i) {
            if (burst_first && dummy) {
                buf[i] = 0xEE;  // 先頭ダミー (読み捨てられるはず)
                burst_first = false;
                continue;
            }
            burst_first = false;
            buf[i] = fifo_pos < fifo_data_len
                         ? fifo_data[fifo_pos++] : 0x00;
        }
        return true;
    }
    void burstEnd() {
        ++op_count;
        ++burst_end_count;
        burst_active = false;
    }
};

// capture_wait 用の偽時計 (値渡しされるためポインタで共有する)
struct FakeNow {
    uint32_t *t;
    uint32_t operator()() const { return *t; }
};
struct FakeDelay {
    uint32_t *t;
    uint32_t step;
    void operator()(uint32_t ms) const { *t += step ? step : ms; }
};

struct ChunkSink {
    uint8_t data[64];
    int len;
    int calls;
    int reject_on_call;  // この回数目の呼び出しで false (-1 でなし)
    ChunkSink() : len(0), calls(0), reject_on_call(-1) {}
    bool operator()(const uint8_t *buf, uint16_t n) {
        ++calls;
        if (calls == reject_on_call) return false;
        for (uint16_t i = 0; i < n; ++i) data[len++] = buf[i];
        return true;
    }
};

struct VsyncTraits : ArduChipMini2MpTraits {
    static const uint8_t kVsyncPolarityMask = 0x03;
    static const uint8_t kVsyncPolarityValue = 0xFE;  // マスク外は無視
};

struct NoRewindTraits : ArduChipMini5MpPlusTraits {
    static const bool kRewind = false;
    static const bool kLowPower = false;
};

int main() {
    // フレームサイズ計算と RAM 判定
    {
        FrameDesc qqvga(160, 120, PixelFormat::Rgb565);
        CHECK(qqvga.row_bytes() == 320);
        CHECK(qqvga.frame_bytes() == 38400);
        CHECK(!qqvga.fits_in_ram(2048));       // ATmega328P SRAM
        CHECK(qqvga.fits_in_ram(512 * 1024));  // PSRAM 想定
        FrameDesc jpeg(640, 480, PixelFormat::Jpeg);
        CHECK(jpeg.frame_bytes() == 0);
        CHECK(!jpeg.fits_in_ram(1u << 20));
        CHECK(bytes_per_pixel(PixelFormat::Yuv422) == 2);
        CHECK(bytes_per_pixel(PixelFormat::Raw8) == 1);
    }

    // RGB565 -> グレースケール既知値
    {
        CHECK(rgb565_to_gray(0x0000) == 0);
        CHECK(rgb565_to_gray(0xFFFF) == 255);
        CHECK(rgb565_to_gray(0xF800) == 76);   // 赤 0.299*255
        CHECK(rgb565_to_gray(0x07E0) == 149);  // 緑 0.587*255
        CHECK(rgb565_to_gray(0x001F) == 28);   // 青 0.114*255
        CHECK(gray_to_rgb565(255) == 0xFFFF);
        CHECK(gray_to_rgb565(0) == 0x0000);
    }

    // 行変換 YUV422 / RGB565
    {
        uint8_t yuv[8] = {10, 128, 20, 128, 30, 128, 40, 128};
        uint8_t out[4];
        FrameDesc d(4, 1, PixelFormat::Yuv422);
        CHECK(row_to_gray(d, yuv, out) == 4);
        CHECK(out[0] == 10 && out[1] == 20 && out[2] == 30 && out[3] == 40);
        uint8_t rgb[4] = {0x00, 0xF8, 0xFF, 0xFF};  // 赤, 白 (LE)
        FrameDesc d2(2, 1, PixelFormat::Rgb565);
        CHECK(row_to_gray(d2, rgb, out) == 2);
        CHECK(out[0] == 76 && out[1] == 255);
        FrameDesc dj(4, 1, PixelFormat::Jpeg);
        CHECK(row_to_gray(dj, yuv, out) == 0);
    }

    // しきい値二値化 (ビットパック)
    {
        uint8_t gray[10] = {0, 50, 100, 127, 128, 200, 255, 30, 129, 0};
        uint8_t packed[2];
        CHECK(threshold_row_packed(gray, 10, 128, packed) == 2);
        // >=128 は index 4,5,6,8 -> 0000 1110 / 1000 0000
        CHECK(packed[0] == 0x0E);
        CHECK(packed[1] == 0x80);
    }

    // ダウンサンプル (ブロック平均)
    {
        uint8_t gray[8] = {0, 10, 20, 30, 100, 100, 200, 200};
        uint8_t out[8];
        CHECK(downsample_row_gray(gray, 8, 2, out) == 4);
        CHECK(out[0] == 5 && out[1] == 25 && out[2] == 100 && out[3] == 200);
        CHECK(downsample_row_gray(gray, 8, 1, out) == 8);
        CHECK(downsample_row_gray(gray, 8, 0, out) == 0);
        CHECK(downsample_row_gray(gray, 7, 2, out) == 3);  // 端切り捨て
    }

    // ヒストグラム・平均輝度
    {
        GrayStats16 s;
        uint8_t row[4] = {0, 16, 128, 255};
        s.add_row(row, 4);
        CHECK(s.count == 4);
        CHECK(s.mean() == 99);  // (0+16+128+255)/4 = 99
        CHECK(s.hist[0] == 1 && s.hist[1] == 1);
        CHECK(s.hist[8] == 1 && s.hist[15] == 1);
        GrayStats256 s256;
        s256.add_row(row, 4);
        CHECK(s256.hist[128] == 1 && s256.mean() == 99);
        s.reset();
        CHECK(s.count == 0 && s.mean() == 0);
    }

    // フレーム間差分要約
    {
        DiffStats d;
        uint8_t cur[4] = {100, 100, 100, 100};
        uint8_t prev[4] = {100, 110, 80, 200};
        d.add_row(cur, prev, 4, 15);
        CHECK(d.count == 4);
        CHECK(d.abs_sum == 130);
        CHECK(d.changed == 2);  // 差20と100
        CHECK(d.mean_abs() == 32);
    }

    // Camera 行ストリーム + ROI 統計
    {
        MockCapture cap;
        Camera<MockCapture> cam(cap);
        uint8_t row_buf[8];
        CountingSink sink;
        FrameDesc desc;
        CHECK(cam.capture_to(sink, row_buf, sizeof(row_buf), &desc));
        CHECK(sink.rows == 4);
        CHECK(desc.width == 8 && desc.height == 4);
        CHECK(cap.end_count == 1);
        // 期待合計: y*32+x*4 の総和
        uint32_t expect = 0;
        for (int y = 0; y < 4; ++y)
            for (int x = 0; x < 8; ++x) expect += y * 32 + x * 4;
        CHECK(sink.sum == expect);

        uint8_t gray_buf[8];
        RoiStatsSink roi_sink(Roi(2, 1, 4, 2), 1, gray_buf, sizeof(gray_buf));
        CHECK(cam.capture_to(roi_sink, row_buf, sizeof(row_buf)));
        CHECK(roi_sink.stats.count == 8);
        // y=1: 40,44,48,52 / y=2: 72,76,80,84 平均 62
        CHECK(roi_sink.stats.mean() == 62);

        RoiStatsSink roi2(Roi(0, 0, 8, 4), 2, gray_buf, sizeof(gray_buf));
        CHECK(cam.capture_to(roi2, row_buf, sizeof(row_buf)));
        CHECK(roi2.stats.count == 8);  // 4列 x 2行

        // ROI がフレームより大きい場合はフレーム範囲へ切り詰める
        // (寸法がドライバ任せの P4 CSI 構成向け)。範囲外を読まない。
        RoiStatsSink roi_big(Roi(0, 0, 1920, 1920), 1,
                             gray_buf, sizeof(gray_buf));
        CHECK(cam.capture_to(roi_big, row_buf, sizeof(row_buf)));
        CHECK(roi_big.stats.count == 32);  // 8x4 全画素
    }

    // Camera 失敗系: sticky、end_frame 保証、clear 後再試行
    {
        MockCapture cap;
        cap.fail_row = 2;
        Camera<MockCapture> cam(cap);
        uint8_t row_buf[8];
        CountingSink sink;
        CHECK(!cam.capture_to(sink, row_buf, sizeof(row_buf)));
        CHECK(cam.fail());
        CHECK(cam.last_error() == Error::Capture);
        CHECK(cap.end_count == 1);  // 失敗でも解放される
        CHECK(!cam.capture_to(sink, row_buf, sizeof(row_buf)));  // sticky
        CHECK(cap.end_count == 1);  // キャプチャに触れていない
        cam.clear();
        cap.fail_row = -1;
        CHECK(cam.capture_to(sink, row_buf, sizeof(row_buf)));

        RejectSink reject;
        CHECK(!cam.capture_to(reject, row_buf, sizeof(row_buf)));
        CHECK(cam.last_error() == Error::SinkRejected);
        cam.clear();
        uint8_t tiny[4];
        CHECK(!cam.capture_to(sink, tiny, sizeof(tiny)));
        CHECK(cam.last_error() == Error::BadFormat);
    }

    // OV5647: ID照合、standby/stream 遷移、表適用
    {
        MockSccb bus;
        Ov5647<MockSccb> sensor(bus);
        CHECK(!sensor.set_streaming(true));  // begin 前
        CHECK(sensor.last_error() == Error::NotBegun);
        sensor.clear();
        CHECK(sensor.begin());
        CHECK(sensor.begun());
        CHECK(bus.write_count == 0);  // begin は書かない
        CHECK(sensor.set_streaming(true));
        CHECK(sensor.streaming());
        CHECK(bus.last_reg == 0x0100 && bus.last_val == 0x01);
        CHECK(sensor.set_streaming(false));
        CHECK(!sensor.streaming());
        CHECK(bus.last_val == 0x00);
        const RegEntry table[3] = {{0x3008, 0x42}, {0x3017, 0xFF},
                                   {0x3018, 0xFF}};
        const int before = bus.write_count;
        CHECK(sensor.apply_table(table, 3));
        CHECK(bus.write_count == before + 3);
        CHECK(sensor.soft_reset());
        CHECK(bus.last_reg == 0x0103);
    }

    // OV5647: ID不一致では設定を書かない
    {
        MockSccb bus;
        bus.id_lo = 0x00;
        Ov5647<MockSccb> sensor(bus);
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::IdentityMismatch);
        CHECK(bus.write_count == 0);
        CHECK(!sensor.set_streaming(true));  // sticky
        CHECK(bus.write_count == 0);
    }

    // OV5647: 輸送失敗
    {
        MockSccb bus;
        bus.fail_read = true;
        Ov5647<MockSccb> sensor(bus);
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::Transport);
        sensor.clear();
        bus.fail_read = false;
        CHECK(sensor.begin());
        bus.fail_write = true;
        CHECK(!sensor.set_streaming(true));
        CHECK(sensor.last_error() == Error::Transport);
    }

    // モード情報・寸法・帯域 (同梱5モード)
    {
        const Ov5647ModeInfo fhd_info =
            ov5647_mode_info(Ov5647Mode::Mipi1920x1080Raw10_30fps);
        CHECK(fhd_info.width == 1920 && fhd_info.height == 1080);
        CHECK(fhd_info.fps == 30 && fhd_info.bits_per_pixel == 10);
        CHECK(!fhd_info.binning);
        const Ov5647ModeInfo bin_info = ov5647_mode_info(
            Ov5647Mode::Mipi1280x960Raw10Binning45fps);
        CHECK(bin_info.width == 1280 && bin_info.height == 960);
        CHECK(bin_info.fps == 45 && bin_info.binning);
        FrameDesc fhd = ov5647_mode_desc(
            Ov5647Mode::Mipi1920x1080Raw10_30fps);
        CHECK(fhd.format == PixelFormat::Raw10);
        CHECK(fhd.row_bytes() == 0);        // パック形式は判定不能
        CHECK(!fhd.fits_in_ram(1u << 20));
        // 1080p30 RAW10: 1920*1080*30*10 = 622,080,000 bit/s
        CHECK(required_bitrate(fhd, 30, 10) == 622080000u);
        FrameDesc raw8 = ov5647_mode_desc(
            Ov5647Mode::Mipi800x640Raw8_50fps);
        CHECK(raw8.format == PixelFormat::Raw8);
        CHECK(raw8.frame_bytes() == 512000);
        CHECK(Ov5647<MockSccb>::kSccbAddr7 == 0x36);
        CHECK(Ov5647<MockSccb>::kRegDelay == 0xeeee);
        CHECK(Ov5647<MockSccb>::kRegEnd == 0xffff);
        uint8_t gray_out[4];
        uint8_t raw10_row[4] = {0, 0, 0, 0};
        CHECK(row_to_gray(fhd, raw10_row, gray_out) == 0);
    }

    // 番兵規約: end で止まる / delay は遅延関数必須
    {
        MockSccb bus;
        Ov5647<MockSccb> sensor(bus);
        CHECK(sensor.begin());
        const RegEntry end_table[4] = {{0x3008, 0x42},
                                       {0xffff, 0x00},
                                       {0x3009, 0x42},
                                       {0x300a, 0x42}};
        CHECK(sensor.apply_table(end_table, 4));
        CHECK(bus.write_count == 1);  // end 以降は書かない
        const RegEntry delay_table[4] = {{0x3008, 0x42},
                                         {0xeeee, 10},
                                         {0x3009, 0x42},
                                         {0xffff, 0x00}};
        CHECK(!sensor.apply_table(delay_table, 4));  // 遅延関数なし
        CHECK(sensor.last_error() == Error::BadFormat);
        CHECK(bus.write_count == 2);  // 番兵自体は書かれていない
        sensor.clear();
        int delay_count = 0;
        uint8_t delay_last = 0;
        DelayRecorder delay_rec = {&delay_count, &delay_last};
        CHECK(sensor.apply_table(delay_table, 4, delay_rec));
        CHECK(delay_count == 1 && delay_last == 10);
        CHECK(bus.write_count == 4);
        CHECK(bus.log_reg[3] == 0x3009);
    }

    // set_streaming_mipi: 0x4800 → 0x0100 の順
    {
        MockSccb bus;
        Ov5647<MockSccb> sensor(bus);
        CHECK(sensor.begin());
        CHECK(sensor.set_streaming_mipi(true));
        CHECK(sensor.streaming());
        CHECK(bus.log_reg[0] == 0x4800 && bus.log_val[0] == 0x24);
        CHECK(bus.log_reg[1] == 0x0100 && bus.log_val[1] == 0x01);
        CHECK(sensor.set_streaming_mipi(false));
        CHECK(!sensor.streaming());
        CHECK(bus.log_reg[2] == 0x4800 && bus.log_val[2] == 0x25);
        CHECK(bus.log_reg[3] == 0x0100 && bus.log_val[3] == 0x00);
    }

    // 同梱表: エントリ数と両端 (出典表の機械変換結果)
    {
        uint16_t count = 0;
        const RegEntry *t = ov5647_mode_table(
            Ov5647Mode::Mipi800x640Raw8_50fps, count);
        CHECK(count == 91);
        CHECK(ov5647_table_entry(t, 0).reg == 0x3034);
        CHECK(ov5647_table_entry(t, 0).value == 0x18);  // RAW8
        CHECK(ov5647_table_entry(t, 90).reg == 0xffff);
        t = ov5647_mode_table(Ov5647Mode::Mipi1920x1080Raw10_30fps,
                              count);
        CHECK(count == 86);
        CHECK(ov5647_table_entry(t, 0).value == 0x1a);  // RAW10
        t = ov5647_mode_table(
            Ov5647Mode::Mipi1280x960Raw10Binning45fps, count);
        CHECK(count == 85);
        t = ov5647_mode_table(Ov5647Mode::Mipi800x1280Raw8_50fps,
                              count);
        CHECK(count == 99);
    }

    // モード適用: 書き込み列が reset表+モード表+AE+banding+
    // stream off と一致する (全5モード)
    {
        const Ov5647Mode modes[5] = {
            Ov5647Mode::Mipi800x640Raw8_50fps,
            Ov5647Mode::Mipi800x800Raw8_50fps,
            Ov5647Mode::Mipi800x1280Raw8_50fps,
            Ov5647Mode::Mipi1280x960Raw10Binning45fps,
            Ov5647Mode::Mipi1920x1080Raw10_30fps};
        for (int m = 0; m < 5; ++m) {
            MockSccb bus;
            Ov5647<MockSccb> sensor(bus);
            int delay_count = 0;
            uint8_t delay_last = 0;
            DelayRecorder delay_rec = {&delay_count, &delay_last};
            CHECK(sensor.begin());
            CHECK(ov5647_apply_mode_mipi(sensor, modes[m], delay_rec));
            CHECK(!sensor.streaming());  // stream off で終わる
            CHECK(delay_count == 1 && delay_last == 10);
            // 期待列: reset表とモード表の番兵以外を順に書く
            int expect = 0;
            const RegEntry *tables[2];
            uint16_t counts[2];
            tables[0] = kOv5647MipiResetTable;
            counts[0] = static_cast<uint16_t>(
                sizeof(kOv5647MipiResetTable) / sizeof(RegEntry));
            tables[1] = ov5647_mode_table(modes[m], counts[1]);
            for (int ti = 0; ti < 2; ++ti) {
                for (uint16_t i = 0; i < counts[ti]; ++i) {
                    const RegEntry e =
                        ov5647_table_entry(tables[ti], i);
                    if (e.reg == 0xffff) break;
                    if (e.reg == 0xeeee) continue;
                    CHECK(bus.log_reg[expect] == e.reg);
                    CHECK(bus.log_val[expect] == e.value);
                    ++expect;
                }
            }
            // AE target (既定 0x50): high=0x56 low=0x49
            // fast_high=0xac fast_low=0x24
            const uint16_t ae_regs[6] = {0x3a0f, 0x3a10, 0x3a1b,
                                         0x3a1e, 0x3a11, 0x3a1f};
            const uint8_t ae_vals[6] = {0x56, 0x49, 0x56,
                                        0x49, 0xac, 0x24};
            for (int i = 0; i < 6; ++i) {
                CHECK(bus.log_reg[expect] == ae_regs[i]);
                CHECK(bus.log_val[expect] == ae_vals[i]);
                ++expect;
            }
            // banding filter 6書き込み (値はモード依存)
            const uint16_t band_regs[6] = {0x3a0a, 0x3a0b, 0x3a0d,
                                           0x3a08, 0x3a09, 0x3a0e};
            for (int i = 0; i < 6; ++i) {
                CHECK(bus.log_reg[expect] == band_regs[i]);
                ++expect;
            }
            if (modes[m] == Ov5647Mode::Mipi1920x1080Raw10_30fps) {
                // sysclk=23520 (10kHz単位), HTS=2271, VTS=1199 から
                // band60=862, max60=1, band50=1035, max50=1
                const int band_at = expect - 6;
                CHECK(bus.log_val[band_at + 0] == 0x03);
                CHECK(bus.log_val[band_at + 1] == 0x5e);
                CHECK(bus.log_val[band_at + 2] == 0x01);
                CHECK(bus.log_val[band_at + 3] == 0x04);
                CHECK(bus.log_val[band_at + 4] == 0x0b);
                CHECK(bus.log_val[band_at + 5] == 0x01);
            }
            // stream off
            CHECK(bus.log_reg[expect] == 0x4800);
            CHECK(bus.log_val[expect] == 0x25);
            ++expect;
            CHECK(bus.log_reg[expect] == 0x0100);
            CHECK(bus.log_val[expect] == 0x00);
            ++expect;
            CHECK(bus.write_count == expect);
        }
    }

    // ID不一致ではモード適用でも一切書かない
    {
        MockSccb bus;
        bus.id_hi = 0x00;
        Ov5647<MockSccb> sensor(bus);
        int delay_count = 0;
        uint8_t delay_last = 0;
        DelayRecorder delay_rec = {&delay_count, &delay_last};
        CHECK(!sensor.begin());
        CHECK(!ov5647_apply_mode_mipi(
            sensor, Ov5647Mode::Mipi1920x1080Raw10_30fps, delay_rec));
        CHECK(bus.write_count == 0);
        CHECK(delay_count == 0);
    }


    // OV2640: ID照合、バンク切替、単発読み書き
    {
        MockSccb8 bus;
        Ov2640<MockSccb8> sensor(bus);
        CHECK(!sensor.write_reg(0x12, 0x80));  // begin 前
        CHECK(sensor.last_error() == Error::NotBegun);
        CHECK(bus.write_count == 0);
        sensor.clear();
        CHECK(sensor.begin());
        CHECK(sensor.begun());
        // begin が書くのはバンク切替 (sensor) の1書き込みだけ
        CHECK(bus.write_count == 1);
        CHECK(bus.log_reg[0] == 0xFF && bus.log_val[0] == 0x01);
        CHECK(sensor.set_bank(Ov2640<MockSccb8>::kBankDsp));
        CHECK(bus.last_reg == 0xFF && bus.last_val == 0x00);
        CHECK(!sensor.set_bank(0x02));
        CHECK(sensor.last_error() == Error::BadFormat);
        sensor.clear();
        uint8_t v = 0;
        CHECK(sensor.read_reg_bank(Ov2640<MockSccb8>::kBankSensor,
                                   0x0A, v));
        CHECK(v == 0x26);
        CHECK(Ov2640<MockSccb8>::kSccbAddr7 == 0x30);
        CHECK(Ov2640<MockSccb8>::kRegDelay == 0x00);
    }

    // OV2640: ID不一致では設定を書かない
    {
        MockSccb8 bus;
        bus.pid = 0x00;
        Ov2640<MockSccb8> sensor(bus);
        int delay_count = 0;
        uint8_t delay_last = 0;
        DelayRecorder delay_rec = {&delay_count, &delay_last};
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::IdentityMismatch);
        // バンク切替の1書き込みのみで、設定は書かれていない
        CHECK(bus.write_count == 1);
        CHECK(!ov2640_apply_mode(
            sensor, Ov2640Mode::Dvp320x240Jpeg50fps, delay_rec));
        CHECK(bus.write_count == 1);
        CHECK(delay_count == 0);
    }

    // OV2640: 輸送失敗
    {
        MockSccb8 bus;
        bus.fail_read = true;
        Ov2640<MockSccb8> sensor(bus);
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::Transport);
        sensor.clear();
        bus.fail_read = false;
        CHECK(sensor.begin());
        bus.fail_write = true;
        CHECK(!sensor.write_reg(0x12, 0x80));
        CHECK(sensor.last_error() == Error::Transport);
    }

    // OV2640 モード情報・FrameDesc 対応 (同梱4モード)
    {
        const Ov2640ModeInfo jpeg =
            ov2640_mode_info(Ov2640Mode::Dvp320x240Jpeg50fps);
        CHECK(jpeg.width == 320 && jpeg.height == 240);
        CHECK(jpeg.fps == 50 && jpeg.format == PixelFormat::Jpeg);
        FrameDesc d = ov2640_mode_desc(Ov2640Mode::Dvp320x240Jpeg50fps);
        CHECK(d.row_bytes() == 0);  // JPEG は可変長
        d = ov2640_mode_desc(Ov2640Mode::Dvp320x240Yuv422Yuyv25fps);
        CHECK(d.format == PixelFormat::Yuv422);
        CHECK(d.row_bytes() == 640);
        CHECK(d.frame_bytes() == 153600);
        d = ov2640_mode_desc(Ov2640Mode::Dvp240x240Rgb565Le25fps);
        CHECK(d.format == PixelFormat::Rgb565);
        CHECK(d.row_bytes() == 480);
        CHECK(d.frame_bytes() == 115200);
        d = ov2640_mode_desc(Ov2640Mode::Dvp640x480Rgb565Le6fps);
        CHECK(d.row_bytes() == 1280);
        CHECK(d.frame_bytes() == 614400);
        CHECK(ov2640_mode_info(Ov2640Mode::Dvp640x480Rgb565Le6fps)
                  .fps == 6);
    }

    // OV2640 番兵規約: reg==0x00 は遅延 (遅延関数必須、書かない)
    {
        MockSccb8 bus;
        Ov2640<MockSccb8> sensor(bus);
        CHECK(sensor.begin());
        const Ov2640RegEntry table[3] = {{0xFF, 0x01},
                                         {0x00, 16},
                                         {0x12, 0x80}};
        const int before = bus.write_count;
        CHECK(!sensor.apply_table(table, 3));  // 遅延関数なし
        CHECK(sensor.last_error() == Error::BadFormat);
        CHECK(bus.write_count == before + 1);  // 番兵自体は書かない
        sensor.clear();
        int delay_count = 0;
        uint8_t delay_last = 0;
        DelayRecorder delay_rec = {&delay_count, &delay_last};
        CHECK(sensor.apply_table(table, 3, delay_rec));
        CHECK(delay_count == 1 && delay_last == 16);
        CHECK(bus.write_count == before + 3);
        CHECK(bus.last_reg == 0x12 && bus.last_val == 0x80);
        // nullptr + count>0 は BadFormat
        CHECK(!sensor.apply_table(0, 1, delay_rec));
        CHECK(sensor.last_error() == Error::BadFormat);
    }

    // OV2640 同梱表: エントリ数と両端 (出典表の機械変換結果)
    {
        uint16_t count = 0;
        const Ov2640RegEntry *t = ov2640_common_table(count);
        CHECK(count == 160);
        CHECK(ov2640_table_entry(t, 0).reg == 0xFF);
        CHECK(ov2640_table_entry(t, 0).value == 0x01);
        CHECK(ov2640_table_entry(t, 2).reg == 0x00);   // 遅延番兵
        CHECK(ov2640_table_entry(t, 2).value == 16);
        t = ov2640_mode_table(Ov2640Mode::Dvp320x240Jpeg50fps, count);
        CHECK(count == 70);
        t = ov2640_mode_table(Ov2640Mode::Dvp320x240Yuv422Yuyv25fps,
                              count);
        CHECK(count == 61);
        t = ov2640_mode_table(Ov2640Mode::Dvp240x240Rgb565Le25fps,
                              count);
        CHECK(count == 61);
        t = ov2640_mode_table(Ov2640Mode::Dvp640x480Rgb565Le6fps,
                              count);
        CHECK(count == 63);
    }

    // OV2640 モード適用: 書き込み列が共通初期化+モード表+
    // 出力サイズ設定と一致する (全4モード)
    {
        const Ov2640Mode modes[4] = {
            Ov2640Mode::Dvp320x240Jpeg50fps,
            Ov2640Mode::Dvp320x240Yuv422Yuyv25fps,
            Ov2640Mode::Dvp240x240Rgb565Le25fps,
            Ov2640Mode::Dvp640x480Rgb565Le6fps};
        for (int m = 0; m < 4; ++m) {
            MockSccb8 bus;
            Ov2640<MockSccb8> sensor(bus);
            int delay_count = 0;
            uint8_t delay_log[8];
            DelayListRecorder delay_rec = {&delay_count, delay_log};
            CHECK(sensor.begin());
            CHECK(ov2640_apply_mode(sensor, modes[m], delay_rec));
            // 期待列: begin のバンク切替 + 共通表 + モード表の
            // 遅延番兵以外を順に書く (バンク切替も通常書き込み)
            int expect = 0;
            CHECK(bus.log_reg[expect] == 0xFF);
            CHECK(bus.log_val[expect] == 0x01);
            ++expect;
            int expect_delays = 0;
            uint16_t counts[2];
            const Ov2640RegEntry *tables[2];
            tables[0] = ov2640_common_table(counts[0]);
            tables[1] = ov2640_mode_table(modes[m], counts[1]);
            for (int ti = 0; ti < 2; ++ti) {
                for (uint16_t i = 0; i < counts[ti]; ++i) {
                    const Ov2640RegEntry e =
                        ov2640_table_entry(tables[ti], i);
                    if (e.reg == 0x00) {
                        CHECK(delay_log[expect_delays] == e.value);
                        ++expect_delays;
                        continue;
                    }
                    CHECK(bus.log_reg[expect] == e.reg);
                    CHECK(bus.log_val[expect] == e.value);
                    ++expect;
                }
            }
            CHECK(delay_count == expect_delays);
            // 出力サイズ設定 (set_outsize): DSP バンク、RESET で挟む
            const Ov2640ModeInfo info = ov2640_mode_info(modes[m]);
            const uint16_t outw =
                static_cast<uint16_t>(info.width / 4);
            const uint16_t outh =
                static_cast<uint16_t>(info.height / 4);
            uint8_t temp = static_cast<uint8_t>((outw >> 8) & 0x03);
            temp = static_cast<uint8_t>(temp | ((outh >> 6) & 0x04));
            const uint8_t out_regs[6] = {0xFF, 0xE0, 0x5A,
                                         0x5B, 0x5C, 0xE0};
            const uint8_t out_vals[6] = {
                0x00, 0x04, static_cast<uint8_t>(outw & 0xFF),
                static_cast<uint8_t>(outh & 0xFF), temp, 0x00};
            for (int i = 0; i < 6; ++i) {
                CHECK(bus.log_reg[expect] == out_regs[i]);
                CHECK(bus.log_val[expect] == out_vals[i]);
                ++expect;
            }
            CHECK(bus.write_count == expect);
        }
    }

    // OV2640 クロック差し替え: モード表の CLKRC / R_DVP_SP だけ置換
    {
        MockSccb8 bus;
        Ov2640<MockSccb8> sensor(bus);
        int delay_count = 0;
        uint8_t delay_log[8];
        DelayListRecorder delay_rec = {&delay_count, delay_log};
        Ov2640ClockOverride ov;
        ov.override_clkrc = true;
        ov.clkrc = 0x42;
        ov.override_r_dvp_sp = true;
        ov.r_dvp_sp = 0x43;
        CHECK(sensor.begin());
        CHECK(ov2640_apply_mode(
            sensor, Ov2640Mode::Dvp240x240Rgb565Le25fps, delay_rec,
            ov));
        // 共通初期化表の CLKRC (0x01) / R_DVP_SP (0x82) は不変、
        // モード表側だけが差し替わる
        int clkrc_01 = 0, clkrc_42 = 0, sp_82 = 0, sp_43 = 0;
        uint8_t bank = 0xFF;
        for (int i = 0; i < bus.write_count; ++i) {
            if (bus.log_reg[i] == 0xFF) bank = bus.log_val[i];
            if (bank == 0x01 && bus.log_reg[i] == 0x11 &&
                bus.log_val[i] == 0x01) ++clkrc_01;
            if (bank == 0x01 && bus.log_reg[i] == 0x11 &&
                bus.log_val[i] == 0x42) ++clkrc_42;
            if (bank == 0x00 && bus.log_reg[i] == 0xD3 &&
                bus.log_val[i] == 0x82) ++sp_82;
            if (bank == 0x00 && bus.log_reg[i] == 0xD3 &&
                bus.log_val[i] == 0x43) ++sp_43;
        }
        CHECK(clkrc_01 == 1 && clkrc_42 == 1);
        CHECK(sp_82 == 1 && sp_43 == 1);
    }

    // OV2640 JPEG 品質: QS へ 63 - quality (0..63 に丸める)
    {
        MockSccb8 bus;
        Ov2640<MockSccb8> sensor(bus);
        CHECK(sensor.begin());
        CHECK(ov2640_set_jpeg_quality(sensor, 17));
        CHECK(bus.log_reg[bus.write_count - 2] == 0xFF);
        CHECK(bus.log_val[bus.write_count - 2] == 0x00);
        CHECK(bus.last_reg == 0x44 && bus.last_val == 63 - 17);
        CHECK(ov2640_set_jpeg_quality(sensor, 100));
        CHECK(bus.last_val == 0);
        CHECK(ov2640_set_jpeg_quality(sensor, -1));
        CHECK(bus.last_val == 63);
    }

    // ArduChip: begin 疎通、不一致では書かない、回復
    {
        MockArduSpi spi;
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        CHECK(!chip.capture_start(desc));  // begin 前
        CHECK(chip.last_error() == Error::NotBegun);
        CHECK(spi.op_count == 0);  // 輸送に触れていない
        chip.clear();
        spi.test1_wrong = true;
        CHECK(!chip.begin());
        CHECK(chip.last_error() == Error::IdentityMismatch);
        CHECK(chip.phase() == ArduChipPhase::NotBegun);
        const int ops = spi.op_count;
        CHECK(!chip.capture_start(desc));  // sticky
        CHECK(spi.op_count == ops);
        chip.clear();
        spi.test1_wrong = false;
        CHECK(chip.begin());
        CHECK(chip.begun());
        CHECK(chip.phase() == ArduChipPhase::Idle);
        CHECK(spi.log_reg[0] == 0x00 && spi.log_val[0] == 0x55);
    }

    // ArduChip: キャプチャ手順・ポーリング・行読み出し (ダミー世代)
    {
        uint8_t data[24];
        for (int i = 0; i < 24; ++i) data[i] = i * 7 + 3;
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 24;
        spi.report_len = 24;
        spi.polls_before_done = 2;
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        CHECK(chip.begin());
        const int writes0 = spi.write_count;
        CHECK(chip.capture_start(desc));
        CHECK(chip.phase() == ArduChipPhase::Capturing);
        // flush (FIFO クリア + TRIG クリア) -> 開始 の順
        CHECK(spi.log_reg[writes0] == 0x04 &&
              spi.log_val[writes0] == 0x01);
        CHECK(spi.log_reg[writes0 + 1] == 0x41 &&
              spi.log_val[writes0 + 1] == 0x01);
        CHECK(spi.log_reg[writes0 + 2] == 0x04 &&
              spi.log_val[writes0 + 2] == 0x02);
        CHECK(!chip.capture_done());  // 未完了は fail にしない
        CHECK(chip.good());
        CHECK(!chip.capture_done());
        uint8_t row[8];
        CHECK(!chip.read_row(0, row, sizeof(row)));  // 状態外
        CHECK(chip.last_error() == Error::Capture);
        chip.clear();
        CHECK(!chip.read_row(0, row, sizeof(row)));  // 回復前は不可
        CHECK(chip.flush());                          // 回復経路
        CHECK(chip.phase() == ArduChipPhase::Idle);
        // ブロッキング待ちで完了まで
        uint32_t clock_t = 0;
        FakeNow now = {&clock_t};
        FakeDelay delay = {&clock_t, 0};
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_wait(1000, now, delay));
        CHECK(chip.phase() == ArduChipPhase::Ready);
        CHECK(chip.fifo_length() == 24);
        CHECK(chip.remaining() == 24);
        for (uint16_t y = 0; y < 3; ++y) {
            CHECK(chip.read_row(y, row, sizeof(row)));
            CHECK(!spi.burst_active);  // 行ごとに CS 解放
            for (int x = 0; x < 8; ++x) {
                CHECK(row[x] == data[y * 8 + x]);
            }
        }
        CHECK(chip.phase() == ArduChipPhase::Idle);  // 読み切り
        CHECK(chip.remaining() == 0);
        CHECK(spi.burst_begin_count == 3);
        CHECK(spi.burst_end_count == 3);
    }

    // ArduChip: 行の飛び・逆行の拒否と flush 破棄
    {
        uint8_t data[24];
        for (int i = 0; i < 24; ++i) data[i] = i;
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 24;
        spi.report_len = 24;
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        uint8_t row[8];
        CHECK(chip.begin());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        CHECK(!chip.read_row(1, row, sizeof(row)));  // 飛び
        CHECK(chip.last_error() == Error::Capture);
        chip.clear();
        CHECK(chip.flush());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        CHECK(chip.read_row(0, row, sizeof(row)));
        CHECK(chip.phase() == ArduChipPhase::Reading);
        CHECK(chip.flush());  // 途中の破棄
        CHECK(chip.phase() == ArduChipPhase::Idle);
    }

    // ArduChip: 長さ検証 (不一致 / 0 / 容量超過 / 形式不正)
    {
        MockArduSpi spi;
        spi.report_len = 23;  // 期待 24 と不一致
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        CHECK(chip.begin());
        CHECK(chip.capture_start(desc));
        CHECK(!chip.capture_done());
        CHECK(chip.fail());
        CHECK(chip.last_error() == Error::Capture);
        CHECK(chip.fifo_length() == 23);  // 診断用に生値を保持
        chip.clear();
        CHECK(chip.flush());
        spi.report_len = 0;
        CHECK(chip.capture_start(desc));
        CHECK(!chip.capture_done());
        CHECK(chip.last_error() == Error::Capture);
        chip.clear();
        CHECK(chip.flush());
        // JPEG で容量超過
        spi.report_len = ArduChipMini2MpTraits::kFifoCapacity + 1;
        FrameDesc jpeg(640, 480, PixelFormat::Jpeg);
        CHECK(chip.capture_start(jpeg));
        CHECK(!chip.capture_done());
        CHECK(chip.last_error() == Error::Capture);
        chip.clear();
        CHECK(chip.flush());
        // 固定長フレームが容量超過なら開始前に BadFormat
        FrameDesc big(1024, 768, PixelFormat::Rgb565);
        const int ops = spi.op_count;
        CHECK(!chip.capture_start(big));
        CHECK(chip.last_error() == Error::BadFormat);
        CHECK(spi.op_count == ops);
        chip.clear();
        CHECK(chip.flush());
        FrameDesc raw10(1920, 1080, PixelFormat::Raw10);
        CHECK(!chip.capture_start(raw10));
        CHECK(chip.last_error() == Error::BadFormat);
    }

    // ArduChip: JPEG 素通し read_to と sink 拒否
    {
        uint8_t data[10] = {0xFF, 0xD8, 1, 2, 3, 4, 5, 6, 0xFF, 0xD9};
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 10;
        spi.report_len = 10;
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc jpeg(640, 480, PixelFormat::Jpeg);
        uint8_t chunk[4];
        CHECK(chip.begin());
        CHECK(chip.capture_start(jpeg));
        CHECK(chip.capture_done());
        uint8_t row[4];
        CHECK(!chip.read_row(0, row, sizeof(row)));  // JPEG は行不可
        CHECK(chip.last_error() == Error::BadFormat);
        chip.clear();
        CHECK(chip.flush());
        CHECK(chip.capture_start(jpeg));
        CHECK(chip.capture_done());
        ChunkSink sink;
        CHECK(chip.read_to(sink, chunk, sizeof(chunk)));
        CHECK(sink.calls == 3);  // 4 + 4 + 2
        CHECK(sink.len == 10);
        CHECK(memcmp(sink.data, data, 10) == 0);
        CHECK(chip.phase() == ArduChipPhase::Idle);
        // sink 拒否
        CHECK(chip.capture_start(jpeg));
        CHECK(chip.capture_done());
        ChunkSink reject;
        reject.reject_on_call = 2;
        CHECK(!chip.read_to(reject, chunk, sizeof(chunk)));
        CHECK(chip.last_error() == Error::SinkRejected);
        chip.clear();
        CHECK(chip.flush());
    }

    // ArduChip: read_burst と read_row の混在、rewind
    {
        uint8_t data[24];
        for (int i = 0; i < 24; ++i) data[i] = i * 3;
        MockArduSpi spi;
        spi.dummy = false;
        spi.fifo_data = data;
        spi.fifo_data_len = 24;
        spi.report_len = 24;
        ArduChip<MockArduSpi, ArduChipMini5MpPlusTraits> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        uint8_t buf[8];
        uint16_t read_out = 0;
        CHECK(chip.begin());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        CHECK(chip.read_burst(buf, 5, read_out));
        CHECK(read_out == 5);
        CHECK(memcmp(buf, data, 5) == 0);
        CHECK(!chip.read_row(0, buf, sizeof(buf)));  // 混在は不可
        CHECK(chip.last_error() == Error::Capture);
        chip.clear();
        CHECK(chip.flush());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        CHECK(chip.read_row(0, buf, sizeof(buf)));
        CHECK(memcmp(buf, data, 8) == 0);  // ダミーなし世代
        CHECK(chip.rewind());
        CHECK(chip.phase() == ArduChipPhase::Ready);
        CHECK(chip.remaining() == 24);
        CHECK(chip.read_row(0, buf, sizeof(buf)));
        CHECK(memcmp(buf, data, 8) == 0);
        CHECK(chip.flush());
        // 複数枚キャプチャ (Plus は対応)
        CHECK(chip.set_capture_frames(3));
        CHECK(spi.regs[0x01] == 3);
        CHECK(!chip.set_capture_frames(8));
        CHECK(chip.last_error() == Error::BadFormat);
    }

    // ArduChip: 非対応 Traits は黙って無視しない
    {
        MockArduSpi spi;
        spi.dummy = false;
        ArduChip<MockArduSpi, NoRewindTraits> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        spi.report_len = 24;
        CHECK(chip.begin());
        CHECK(!chip.set_low_power(true));
        CHECK(chip.last_error() == Error::BadFormat);
        chip.clear();
        CHECK(chip.flush());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        CHECK(!chip.rewind());
        CHECK(chip.last_error() == Error::BadFormat);
        chip.clear();
        CHECK(chip.flush());
        // Mini-2MP は複数枚非対応
        MockArduSpi spi2;
        ArduChip<MockArduSpi> chip2(spi2);
        CHECK(chip2.begin());
        CHECK(!chip2.set_capture_frames(2));
        CHECK(chip2.last_error() == Error::BadFormat);
        chip2.clear();
        CHECK(chip2.flush());
        CHECK(chip2.set_capture_frames(1));
    }

    // ArduChip: 低電力・センサー電源 (他ビット保持)
    {
        MockArduSpi spi;
        spi.regs[0x03] = 0x01;  // TIM の他ビット
        spi.regs[0x06] = 0x10;  // GPIO の他ビット
        ArduChip<MockArduSpi> chip(spi);
        CHECK(chip.begin());
        CHECK(chip.set_low_power(true));
        CHECK(spi.regs[0x03] == 0x41);
        CHECK(chip.set_low_power(false));
        CHECK(spi.regs[0x03] == 0x01);
        CHECK(chip.set_sensor_power(true));
        CHECK(spi.regs[0x06] == 0x14);  // LDO セット、PWDN クリア
        CHECK(chip.set_sensor_power(false));
        CHECK(spi.regs[0x06] == 0x12);  // PWDN セット、LDO クリア
        // 単発読み書きは Idle のみ
        uint8_t value = 0;
        CHECK(chip.write_reg(0x03, 0x00));
        CHECK(chip.read_reg(0x03, value));
        CHECK(value == 0x00);
    }

    // ArduChip: capture_wait タイムアウトと回復
    {
        MockArduSpi spi;
        spi.report_len = 24;
        spi.polls_before_done = 1000000;
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        uint32_t clock_t = 0;
        FakeNow now = {&clock_t};
        FakeDelay delay = {&clock_t, 10};
        CHECK(chip.begin());
        CHECK(chip.capture_start(desc));
        CHECK(!chip.capture_wait(25, now, delay));
        CHECK(chip.last_error() == Error::Capture);
        chip.clear();
        CHECK(chip.flush());
        CHECK(chip.phase() == ArduChipPhase::Idle);
    }

    // ArduChip: バースト輸送失敗でも CS は解放され、回復は flush
    {
        uint8_t data[24];
        for (int i = 0; i < 24; ++i) data[i] = i;
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 24;
        spi.report_len = 24;
        ArduChip<MockArduSpi> chip(spi);
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        uint8_t row[8];
        CHECK(chip.begin());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        spi.fail_burst = true;
        CHECK(!chip.read_row(0, row, sizeof(row)));
        CHECK(chip.last_error() == Error::Transport);
        CHECK(!spi.burst_active);  // burstEnd は呼ばれている
        CHECK(spi.burst_end_count == 1);
        chip.clear();
        const int ops = spi.op_count;
        CHECK(!chip.read_row(0, row, sizeof(row)));  // 回復前
        CHECK(spi.op_count == ops);
        spi.fail_burst = false;
        CHECK(chip.flush());
        CHECK(chip.capture_start(desc));
        CHECK(chip.capture_done());
        CHECK(chip.read_row(0, row, sizeof(row)));
        CHECK(memcmp(row, data, 8) == 0);
    }

    // ArduChipCapture アダプタ: Camera 行ストリーム接続
    {
        uint8_t data[24];
        for (int i = 0; i < 24; ++i) data[i] = i * 5 + 1;
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 24;
        spi.report_len = 24;
        ArduChip<MockArduSpi> chip(spi);
        uint32_t clock_t = 0;
        FakeNow now = {&clock_t};
        FakeDelay delay = {&clock_t, 0};
        FrameDesc desc(4, 3, PixelFormat::Rgb565);
        CHECK(chip.begin());
        // 生成関数経由 (ラムダ型を書かない形)
        auto capture = make_arduchip_capture(chip, desc, 1000,
                                             now, delay);
        Camera<decltype(capture)> camera(capture);
        uint8_t row_buf[8];
        CountingSink sink;
        FrameDesc got;
        CHECK(camera.capture_to(sink, row_buf, sizeof(row_buf), &got));
        CHECK(sink.rows == 3);
        CHECK(got.width == 4 && got.height == 3);
        uint32_t expect = 0;
        for (int i = 0; i < 24; ++i) expect += data[i];
        CHECK(sink.sum == expect);
        CHECK(chip.phase() == ArduChipPhase::Idle);
    }

    // ArduChipCapture アダプタ: JPEG チャンク意味論
    {
        uint8_t data[10] = {0xFF, 0xD8, 1, 2, 3, 4, 5, 6, 0xFF, 0xD9};
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 10;
        spi.report_len = 10;
        ArduChip<MockArduSpi> chip(spi);
        uint32_t clock_t = 0;
        FakeNow now = {&clock_t};
        FakeDelay delay = {&clock_t, 0};
        FrameDesc jpeg(640, 480, PixelFormat::Jpeg);
        CHECK(chip.begin());
        auto capture = make_arduchip_capture(chip, jpeg, 1000,
                                             now, delay, 4);
        FrameDesc desc;
        CHECK(capture.begin_frame(desc));
        CHECK(desc.format == PixelFormat::Jpeg);
        CHECK(desc.width == 4 && desc.height == 3);  // チャンク数
        uint8_t buf[4];
        CHECK(capture.read_row(0, buf, sizeof(buf)));
        CHECK(capture.last_chunk_bytes() == 4);
        CHECK(memcmp(buf, data, 4) == 0);
        CHECK(capture.read_row(1, buf, sizeof(buf)));
        CHECK(capture.read_row(2, buf, sizeof(buf)));
        CHECK(capture.last_chunk_bytes() == 2);
        CHECK(buf[0] == 0xFF && buf[1] == 0xD9);
        CHECK(buf[2] == 0 && buf[3] == 0);  // 残りは 0 埋め
        capture.end_frame();
        CHECK(chip.phase() == ArduChipPhase::Idle);
    }


    // ---- 公開前監査の回帰テスト (2026-12-22) ----
    {
        // Raw10 / 高さ0 JPEG / null バッファは空成功しない
        MockCapture cap;
        cap.desc = FrameDesc(1920, 3, PixelFormat::Raw10);
        Camera<MockCapture> cam(cap);
        CountingSink sink;
        uint8_t row_buf[64];
        CHECK(!cam.capture_to(sink, row_buf, sizeof(row_buf)));
        CHECK(cam.last_error() == Error::BadFormat);
        CHECK(cap.end_count == 1);  // begin 成功後は必ず解放
        cap.desc = FrameDesc(640, 0, PixelFormat::Jpeg);
        cam.clear();
        CHECK(!cam.capture_to(sink, row_buf, sizeof(row_buf)));
        CHECK(cap.end_count == 2);
        cam.clear();
        CHECK(!cam.capture_to(sink, 0, 0));
        // fits_in_ram の巻き戻り
        FrameDesc huge(32895, 65283, PixelFormat::Rgb565);
        CHECK(!huge.fits_in_ram(2048));
        // threshold インプレース
        uint8_t gray16[16];
        memset(gray16, 255, sizeof(gray16));
        CHECK(threshold_row_packed(gray16, 16, 128, gray16) == 2);
        CHECK(gray16[0] == 0xFF && gray16[1] == 0xFF);
        // 統計飽和 (巻き戻らない)
        GrayStats16 sat;
        sat.count = 16843008u;  // 白画素で sum が上限付近
        sat.sum = 0xFFFFFF00u;
        for (int i = 0; i < 32; ++i) sat.add(255);
        CHECK(sat.sum > 0xFFFFFF00u);  // 飽和で凍結、巻き戻らない
        CHECK(sat.mean() > 200);
        // ROI 空集合は失敗
        MockCapture cap2;
        Camera<MockCapture> cam2(cap2);
        uint8_t gray_buf[8];
        RoiStatsSink empty_roi(Roi(100, 100, 10, 10), 1, gray_buf,
                               sizeof(gray_buf));
        CHECK(!cam2.capture_to(empty_roi, row_buf, sizeof(row_buf)));
        CHECK(cam2.last_error() == Error::SinkRejected);
    }
    {
        // 無効モードは書き込み前に BadFormat + sticky
        MockSccb bus;
        Ov5647<MockSccb> sensor(bus);
        CHECK(sensor.begin());
        int dc = 0; uint8_t dl = 0;
        DelayRecorder delay = {&dc, &dl};
        const int before = bus.write_count;
        CHECK(!ov5647_apply_mode_mipi(
            sensor, static_cast<Ov5647Mode>(99), delay));
        CHECK(sensor.fail());
        CHECK(sensor.last_error() == Error::BadFormat);
        CHECK(bus.write_count == before);
        // AE target 上限で化けない
        sensor.clear();
        CHECK(ov5647_set_ae_target(sensor, 255));
        CHECK(bus.log_val[bus.write_count - 6] == 255);
        // banding ガードは sticky
        sensor.clear();
        CHECK(!ov5647_set_banding_filter_mipi(sensor));
        CHECK(sensor.fail());
    }
    {
        MockSccb8 bus;
        Ov2640<MockSccb8> sensor(bus);
        CHECK(sensor.begin());
        int dc = 0; uint8_t dl = 0;
        DelayRecorder delay = {&dc, &dl};
        const int before = bus.write_count;
        CHECK(!ov2640_apply_mode(sensor, static_cast<Ov2640Mode>(99),
                                 delay));
        CHECK(sensor.fail());
        CHECK(bus.write_count == before);
    }
    {
        // Plus Traits: 8MiB ちょうど / +1 の境界
        uint8_t data[16] = {0};
        MockArduSpi spi;
        spi.dummy = false;
        spi.fifo_data = data;
        spi.fifo_data_len = sizeof(data);
        spi.report_len = 8UL * 1024 * 1024;
        ArduChip<MockArduSpi, ArduChipMini5MpPlusTraits> chip(spi);
        CHECK(chip.begin());
        CHECK(chip.capture_start(FrameDesc(640, 480, PixelFormat::Jpeg)));
        CHECK(chip.capture_done());
        CHECK(chip.fifo_length() == 8UL * 1024 * 1024);
        CHECK(chip.flush());
        spi.report_len = 8UL * 1024 * 1024 + 1;
        CHECK(chip.capture_start(FrameDesc(640, 480, PixelFormat::Jpeg)));
        CHECK(!chip.capture_done());
        CHECK(chip.fail());
        chip.clear();
        CHECK(chip.flush());
        // 未初期化失敗は clear -> begin で回復 (flush 罠なし)
        MockArduSpi spi2;
        ArduChip<MockArduSpi> chip2(spi2);
        CHECK(!chip2.capture_start(FrameDesc(8, 4, PixelFormat::Gray8)));
        chip2.clear();
        CHECK(chip2.begin());
        // read_burst 後の read_row(0xFFFF) 突破不可
        spi2.fifo_data = data;
        spi2.fifo_data_len = sizeof(data);
        spi2.report_len = 32;  // 8x4 Gray8
        CHECK(chip2.capture_start(FrameDesc(8, 4, PixelFormat::Gray8)));
        CHECK(chip2.capture_done());
        uint8_t buf[8];
        uint16_t read_out = 0;
        CHECK(chip2.read_burst(buf, 8, read_out));
        CHECK(!chip2.read_row(0xFFFF, buf, sizeof(buf)));
        chip2.clear();
        CHECK(chip2.flush());
        // write_reg 範囲外・frames=0 は輸送に触れる前に BadFormat
        const int ops = spi2.op_count;
        CHECK(!chip2.write_reg(0x84, 0x02));
        chip2.clear();
        CHECK(!chip2.set_capture_frames(0));
        chip2.clear();
        CHECK(spi2.op_count == ops);
    }
    {
        // Camera 経由 JPEG: last_chunk_bytes が完了後も読める
        uint8_t data[10] = {0xFF, 0xD8, 1, 2, 3, 4, 5, 6, 0xFF, 0xD9};
        MockArduSpi spi;
        spi.fifo_data = data;
        spi.fifo_data_len = 10;
        spi.report_len = 10;
        ArduChip<MockArduSpi> chip(spi);
        uint32_t clock_t = 0;
        FakeNow now = {&clock_t};
        FakeDelay delay = {&clock_t, 0};
        CHECK(chip.begin());
        auto capture = make_arduchip_capture(
            chip, FrameDesc(640, 480, PixelFormat::Jpeg), 1000, now,
            delay, 4);
        Camera<decltype(capture)> cam(capture);
        CountingSink sink;
        uint8_t row_buf[8];  // chunk_len より大きくても可
        CHECK(cam.capture_to(sink, row_buf, sizeof(row_buf)));
        CHECK(capture.last_chunk_bytes() == 2);
    }


    {
        // Issue #3 回帰: 再 begin 失敗後は clear() だけでは
        // ID 再照合を迂回できない (OV5647 / OV2640 / ArduChip)
        MockSccb bus;
        Ov5647<MockSccb> sensor(bus);
        CHECK(sensor.begin());
        CHECK(sensor.set_streaming(true));
        bus.id_hi = 0x00;  // ID が変わった想定
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::IdentityMismatch);
        CHECK(!sensor.begun());
        CHECK(!sensor.streaming());
        sensor.clear();
        const int wc = bus.write_count;
        CHECK(!sensor.write_reg(0x0100, 0x01));
        CHECK(sensor.last_error() == Error::NotBegun);
        CHECK(bus.write_count == wc);  // 輸送に触れていない
        sensor.clear();
        bus.id_hi = 0x56;
        CHECK(sensor.begin());  // 再照合を通れば回復
        CHECK(sensor.write_reg(0x0100, 0x01));
        // 輸送不良での再 begin 失敗も同じ
        bus.fail_read = true;
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::Transport);
        sensor.clear();
        CHECK(!sensor.set_streaming(true));
        CHECK(sensor.last_error() == Error::NotBegun);
        sensor.clear();
        bus.fail_read = false;
        CHECK(sensor.begin());
    }
    {
        MockSccb8 bus;
        Ov2640<MockSccb8> sensor(bus);
        CHECK(sensor.begin());
        bus.pid = 0x00;
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::IdentityMismatch);
        CHECK(!sensor.begun());
        sensor.clear();
        const int wc = bus.write_count;
        CHECK(!sensor.write_reg(0x11, 0x00));
        CHECK(sensor.last_error() == Error::NotBegun);
        CHECK(bus.write_count == wc);
        sensor.clear();
        bus.pid = 0x26;
        CHECK(sensor.begin());
        CHECK(sensor.write_reg(0x11, 0x00));
        bus.fail_read = true;
        CHECK(!sensor.begin());
        CHECK(sensor.last_error() == Error::Transport);
        sensor.clear();
        CHECK(!sensor.write_reg(0x11, 0x00));
        CHECK(sensor.last_error() == Error::NotBegun);
        sensor.clear();
        bus.fail_read = false;
        CHECK(sensor.begin());
    }
    {
        MockArduSpi spi;
        ArduChip<MockArduSpi> chip(spi);
        CHECK(chip.begin());
        CHECK(chip.phase() == ArduChipPhase::Idle);
        spi.test1_wrong = true;
        CHECK(!chip.begin());
        CHECK(chip.last_error() == Error::IdentityMismatch);
        CHECK(!chip.begun());
        CHECK(chip.phase() == ArduChipPhase::NotBegun);
        chip.clear();
        const int ops = spi.op_count;
        CHECK(!chip.write_reg(0x03, 0x00));
        CHECK(chip.last_error() == Error::NotBegun);
        CHECK(spi.op_count == ops);
        chip.clear();
        CHECK(!chip.capture_start(FrameDesc(8, 4, PixelFormat::Gray8)));
        CHECK(chip.last_error() == Error::NotBegun);
        chip.clear();
        spi.test1_wrong = false;
        CHECK(chip.begin());  // 再確認を通れば回復
        CHECK(chip.write_reg(0x03, 0x00));
        // 輸送不良での再 begin 失敗も同じ
        spi.fail_write = true;
        CHECK(!chip.begin());
        CHECK(chip.last_error() == Error::Transport);
        CHECK(chip.phase() == ArduChipPhase::NotBegun);
        chip.clear();
        CHECK(!chip.capture_start(FrameDesc(8, 4, PixelFormat::Gray8)));
        CHECK(chip.last_error() == Error::NotBegun);
        chip.clear();
        spi.fail_write = false;
        CHECK(chip.begin());
    }
    {
        // Issue #5 回帰: VSYNC 極性 Traits は begin() で TIM へ
        // 実際に適用される (既定マスク 0 では触らない)
        MockArduSpi spi;
        spi.regs[0x03] = 0x40;  // TIM 既存ビット (低電力) は保持
        ArduChip<MockArduSpi, VsyncTraits> chip(spi);
        CHECK(chip.begin());
        CHECK(spi.regs[0x03] == 0x42);  // 0x40 | (0xFE & 0x03)
        MockArduSpi spi2;
        spi2.regs[0x03] = 0x40;
        ArduChip<MockArduSpi> chip2(spi2);  // 既定 Traits
        CHECK(chip2.begin());
        CHECK(spi2.regs[0x03] == 0x40);
        bool tim_written = false;
        for (int i = 0; i < spi2.write_count; ++i) {
            if (spi2.log_reg[i] == 0x03) tim_written = true;
        }
        CHECK(!tim_written);
        // VSYNC 適用の輸送不良では begin 失敗 + NotBegun
        MockArduSpi spi3;
        ArduChip<MockArduSpi, VsyncTraits> chip3(spi3);
        CHECK(chip3.begin());
        spi3.fail_read = true;  // modify_reg の読みで失敗
        CHECK(!chip3.begin());
        CHECK(chip3.last_error() == Error::Transport);
        CHECK(chip3.phase() == ArduChipPhase::NotBegun);
    }

    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
