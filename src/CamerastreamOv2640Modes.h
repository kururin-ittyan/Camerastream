// CamerastreamOv2640Modes.h - OV2640 DVP モード初期化表 (opt-in)
// Version 0.5.2
//
// 本ファイルのレジスタ表と適用手順は Espressif esp_cam_sensor
// ドライバ由来で、Apache License 2.0 のもとで配布される。
// 本体 LICENSE (Pinstream 系) とは別扱いであり、全文は
// THIRD_PARTY_LICENSES/Apache-2.0.txt、帰属は NOTICE を参照。
// レジスタ名・マクロ値の定義元 ov2640_regs.h には OpenMV 由来の
// MIT 表記 (Copyright (c) 2013/2014 Ibrahim Abdelkader) が併記
// されている。本ファイルではマクロを数値へ展開して名前を持ち込んで
// いないが、帰属として NOTICE に併記を反映している。
//
// SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
// SPDX-License-Identifier: Apache-2.0
//
// 出典: espressif/esp-video-components
//   commit 3b68e4b (docs/OV2640_INIT_TABLE.md 調査時点)
//   esp_cam_sensor/sensors/ov2640/private_include/
//     ov2640_settings.h (共通初期化表 ov2640_settings_cif、
//       形式表・窓切替・init_reglist_*_common マクロ)
//     ov2640_dvp_8bit_20Minput_320x240_jpeg_50fps.h
//     ov2640_dvp_8bit_20Minput_320x240_yuv422_yuyv_25fps.h
//     ov2640_dvp_8bit_20Minput_240x240_rgb565_le_25fps.h
//     ov2640_dvp_8bit_20Minput_640x480_rgb565_le_6fps.h
//     ov2640_regs.h (レジスタ名・マクロ値。OpenMV / MIT 併記)
//   esp_cam_sensor/sensors/ov2640/ov2640.c
//     (set_format / set_outsize / set_jpeg_quality 等)
//   esp_cam_sensor/sensors/ov2640/include/ov2640.h、
//   private_include/ov2640_types.h (SCCB アドレス・PID・バンク値)
//
// 変更点 (Apache-2.0 第4条(b)に基づく明記):
//   - 型名 ov2640_reginfo_t を camerastream::Ov2640RegEntry に置換
//   - マクロ合成 (窓切替・形式表・init_reglist_*_common) と
//     定数式・マクロ値を機械的に展開して数値化した。展開後の
//     エントリ列が出典表 (マクロ展開後) と完全一致することを、
//     出典ヘッダを実際にコンパイルしてダンプした列との比較で
//     確認済み (共通160 / JPEG70 / YUV422 61 / 240x240 61 /
//     VGA 63 エントリ)
//   - 遅延番兵 reg == 0x00 (val = ms) は出典どおり保持し、
//     終端番兵は無く件数で管理する (出典と同じ)
//   - バンク切替エントリは重複省略せずそのまま書く
//     (出典ドライバはバンク状態を追跡して重複書き込みを省くが、
//     全エントリ書いても等価)
//   - AVR では表を PROGMEM へ配置し、pgm_read 経由で読む形に変更
//   - 手順関数を C++ テンプレート化し、読み書き失敗時の扱いを
//     Camerastream の状態語彙 (sticky fail) に合わせた
//   - クロック系エントリ (CLKRC / R_DVP_SP) の差し替え口
//     (Ov2640ClockOverride) を追加した。既定では出典値のまま
//
// 前提: DVP 8bit、XCLK 20MHz 入力。QVGA (320x240) RGB565 の
// 完成表は出典に無いため同梱せず、RGB565 行統計は 240x240 表で
// 代替する。ArduCAM-Mini モジュール内蔵 XCLK の周波数は公式資料で
// 未確認であり、20MHz 前提と違う場合はフレームレート・露出
// スケールと CLKRC / R_DVP_SP の適正値がずれる。実機で問題が
// 出たら Ov2640ClockOverride でクロック系エントリだけ差し替える
// こと (値は勝手に変えていない)。
// JPEG 表は IMAGE_MODE に HREF_VSYNC ビットを含む。ArduChip が
// VSYNC / HREF のどちらでフレーム境界を取るかとの整合は
// 実機確認項目 (docs/FIFO_BACKEND.md 参照)。
// 実機未検証: 表の正しさは出典ドライバの実績に依るもので、
// 本ライブラリでの実機確認はまだ行っていない。
#ifndef CAMERASTREAM_OV2640_MODES_H
#define CAMERASTREAM_OV2640_MODES_H

#include <stddef.h>
#include <stdint.h>

#include "CamerastreamOv2640.h"

// AVR では const 表が RAM を消費しないよう PROGMEM へ置く。
// 他アーキテクチャでは通常の const 配置 (未使用表はリンク時に落ちる)。
#if defined(__AVR__)
#include <avr/pgmspace.h>
#define CAMERASTREAM_OV2640_TABLE_ATTR PROGMEM
#else
#define CAMERASTREAM_OV2640_TABLE_ATTR
#endif

namespace camerastream {

// 共通初期化表 (ov2640_settings_cif) (出典: ov2640_settings.h、160 エントリ)
static const Ov2640RegEntry kOv2640CommonTable[] CAMERASTREAM_OV2640_TABLE_ATTR = {
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x12, 0x80},
    {0x00, 0x10},  // delay 16ms
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x2c, 0xff},
    {0x2e, 0xdf},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x3c, 0x32},
    {0x11, 0x01},  // CLKRC (clock, replaceable)
    {0x09, 0x02},
    {0x04, 0x28},
    {0x13, 0xe5},
    {0x14, 0x08},
    {0x2c, 0x0c},
    {0x33, 0x78},
    {0x3a, 0x33},
    {0x3b, 0xfb},
    {0x3e, 0x00},
    {0x43, 0x11},
    {0x16, 0x10},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0},
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87},
    {0x0e, 0x41},
    {0x4c, 0x00},
    {0x4a, 0x81},
    {0x21, 0x99},
    {0x24, 0x40},
    {0x25, 0x38},
    {0x26, 0x82},
    {0x5c, 0x00},
    {0x63, 0x00},
    {0x61, 0x70},
    {0x62, 0x80},
    {0x7c, 0x05},
    {0x20, 0x80},
    {0x28, 0x30},
    {0x6c, 0x00},
    {0x6d, 0x80},
    {0x6e, 0x00},
    {0x70, 0x02},
    {0x71, 0x94},
    {0x73, 0xc1},
    {0x3d, 0x34},
    {0x5a, 0x57},
    {0x4f, 0xbb},
    {0x50, 0x9c},
    {0x12, 0x20},
    {0x17, 0x11},
    {0x18, 0x43},
    {0x19, 0x00},
    {0x1a, 0x25},
    {0x32, 0x89},
    {0x37, 0xc0},
    {0x4f, 0xca},
    {0x50, 0xa8},
    {0x6d, 0x00},
    {0x3d, 0x38},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe5, 0x7f},
    {0xf9, 0xc0},
    {0x41, 0x24},
    {0xe0, 0x14},
    {0x76, 0xff},
    {0x33, 0xa0},
    {0x42, 0x20},
    {0x43, 0x18},
    {0x4c, 0x00},
    {0x87, 0x50},
    {0x88, 0x3f},
    {0xd7, 0x03},
    {0xd9, 0x10},
    {0xd3, 0x82},  // R_DVP_SP (clock, replaceable)
    {0xc8, 0x08},
    {0xc9, 0x80},
    {0x7c, 0x00},
    {0x7d, 0x00},
    {0x7c, 0x03},
    {0x7d, 0x48},
    {0x7d, 0x48},
    {0x7c, 0x08},
    {0x7d, 0x20},
    {0x7d, 0x10},
    {0x7d, 0x0e},
    {0x90, 0x00},
    {0x91, 0x0e},
    {0x91, 0x1a},
    {0x91, 0x31},
    {0x91, 0x5a},
    {0x91, 0x69},
    {0x91, 0x75},
    {0x91, 0x7e},
    {0x91, 0x88},
    {0x91, 0x8f},
    {0x91, 0x96},
    {0x91, 0xa3},
    {0x91, 0xaf},
    {0x91, 0xc4},
    {0x91, 0xd7},
    {0x91, 0xe8},
    {0x91, 0x20},
    {0x92, 0x00},
    {0x93, 0x06},
    {0x93, 0xe3},
    {0x93, 0x05},
    {0x93, 0x05},
    {0x93, 0x00},
    {0x93, 0x04},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x93, 0x00},
    {0x96, 0x00},
    {0x97, 0x08},
    {0x97, 0x19},
    {0x97, 0x02},
    {0x97, 0x0c},
    {0x97, 0x24},
    {0x97, 0x30},
    {0x97, 0x28},
    {0x97, 0x26},
    {0x97, 0x02},
    {0x97, 0x98},
    {0x97, 0x80},
    {0x97, 0x00},
    {0x97, 0x00},
    {0xa4, 0x00},
    {0xa8, 0x00},
    {0xc5, 0x11},
    {0xc6, 0x51},
    {0xbf, 0x80},
    {0xc7, 0x10},
    {0xb6, 0x66},
    {0xb8, 0xa5},
    {0xb7, 0x64},
    {0xb9, 0x7c},
    {0xb3, 0xaf},
    {0xb4, 0x97},
    {0xb5, 0xff},
    {0xb0, 0xc5},
    {0xb1, 0x94},
    {0xb2, 0x0f},
    {0xc4, 0x5c},
    {0xc3, 0xff},
    {0x7f, 0x00},
    {0xe5, 0x1f},
    {0xe1, 0x67},
    {0xdd, 0x7f},
    {0xda, 0x00},  // IMAGE_MODE
    {0xe0, 0x00},
    {0x05, 0x00},
};

// 320x240 JPEG 50fps (出典: ov2640_dvp_8bit_20Minput_320x240_jpeg_50fps.h、70 エントリ)
static const Ov2640RegEntry kOv2640Dvp320x240Jpeg50fpsTable[] CAMERASTREAM_OV2640_TABLE_ATTR = {
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x05, 0x01},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x12, 0x20},
    {0x03, 0x0a},
    {0x32, 0x89},
    {0x17, 0x11},
    {0x18, 0x43},
    {0x19, 0x00},
    {0x1a, 0x25},
    {0x4f, 0xca},
    {0x50, 0xa8},
    {0x5a, 0x23},
    {0x6d, 0x00},
    {0x3d, 0x38},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0},
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87},
    {0x0e, 0x41},
    {0x4c, 0x00},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xc0, 0x32},
    {0xc1, 0x25},
    {0x8c, 0x00},
    {0x51, 0x64},
    {0x52, 0x4a},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x86, 0x3d},
    {0x50, 0x80},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x51, 0x64},
    {0x52, 0x4a},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x5a, 0x50},
    {0x5b, 0x3c},
    {0x5c, 0x00},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x11, 0x00},  // CLKRC (clock, replaceable)
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xd3, 0x08},  // R_DVP_SP (clock, replaceable)
    {0x44, 0x11},  // QS (JPEG quality)
    {0x05, 0x00},
    {0x00, 0x05},  // delay 5ms
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x14},
    {0xda, 0x12},  // IMAGE_MODE
    {0xd7, 0x03},
    {0xe1, 0x77},
    {0xe5, 0x1f},
    {0xd9, 0x10},
    {0xdf, 0x80},
    {0x33, 0x80},
    {0x3c, 0x10},
    {0xeb, 0x30},
    {0xdd, 0x7f},
    {0xe0, 0x00},
    {0x00, 0x10},  // delay 16ms
};

// 320x240 YUV422 YUYV 25fps (出典: ov2640_dvp_8bit_20Minput_320x240_yuv422_yuyv_25fps.h、61 エントリ)
static const Ov2640RegEntry kOv2640Dvp320x240Yuv422Yuyv25fpsTable[] CAMERASTREAM_OV2640_TABLE_ATTR = {
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x05, 0x01},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x12, 0x20},
    {0x03, 0x0a},
    {0x32, 0x89},
    {0x17, 0x11},
    {0x18, 0x43},
    {0x19, 0x00},
    {0x1a, 0x25},
    {0x4f, 0xca},
    {0x50, 0xa8},
    {0x5a, 0x23},
    {0x6d, 0x00},
    {0x3d, 0x38},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0},
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87},
    {0x0e, 0x41},
    {0x4c, 0x00},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xc0, 0x32},
    {0xc1, 0x25},
    {0x8c, 0x00},
    {0x51, 0x64},
    {0x52, 0x4a},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x86, 0x3d},
    {0x50, 0x80},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x51, 0x64},
    {0x52, 0x4a},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x5a, 0x50},
    {0x5b, 0x3c},
    {0x5c, 0x00},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x11, 0x83},  // CLKRC (clock, replaceable)
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xd3, 0x88},  // R_DVP_SP (clock, replaceable)
    {0x05, 0x00},
    {0x00, 0x05},  // delay 5ms
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xda, 0x00},  // IMAGE_MODE
    {0xd7, 0x01},
    {0xe1, 0x67},
    {0xe0, 0x00},
};

// 240x240 RGB565 LE 25fps (出典: ov2640_dvp_8bit_20Minput_240x240_rgb565_le_25fps.h、61 エントリ)
static const Ov2640RegEntry kOv2640Dvp240x240Rgb565Le25fpsTable[] CAMERASTREAM_OV2640_TABLE_ATTR = {
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x05, 0x01},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x12, 0x20},
    {0x03, 0x0a},
    {0x32, 0x89},
    {0x17, 0x11},
    {0x18, 0x43},
    {0x19, 0x00},
    {0x1a, 0x25},
    {0x4f, 0xca},
    {0x50, 0xa8},
    {0x5a, 0x23},
    {0x6d, 0x00},
    {0x3d, 0x38},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0},
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87},
    {0x0e, 0x41},
    {0x4c, 0x00},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xc0, 0x32},
    {0xc1, 0x25},
    {0x8c, 0x00},
    {0x51, 0x64},
    {0x52, 0x4a},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x86, 0x3d},
    {0x50, 0x80},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x51, 0x4b},
    {0x52, 0x4a},
    {0x53, 0x32},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x5a, 0x3c},
    {0x5b, 0x3c},
    {0x5c, 0x00},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x11, 0x83},  // CLKRC (clock, replaceable)
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xd3, 0x88},  // R_DVP_SP (clock, replaceable)
    {0x05, 0x00},
    {0x00, 0x05},  // delay 5ms
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xda, 0x09},  // IMAGE_MODE
    {0xd7, 0x03},
    {0xe1, 0x77},
    {0xe0, 0x00},
};

// 640x480 RGB565 LE 6fps (出典: ov2640_dvp_8bit_20Minput_640x480_rgb565_le_6fps.h、63 エントリ)
static const Ov2640RegEntry kOv2640Dvp640x480Rgb565Le6fpsTable[] CAMERASTREAM_OV2640_TABLE_ATTR = {
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x05, 0x01},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x12, 0x40},
    {0x03, 0x0a},
    {0x32, 0x09},
    {0x17, 0x11},
    {0x18, 0x43},
    {0x19, 0x00},
    {0x1a, 0x4b},
    {0x37, 0xc0},
    {0x4f, 0xca},
    {0x50, 0xa8},
    {0x5a, 0x23},
    {0x6d, 0x00},
    {0x3d, 0x38},
    {0x39, 0x92},
    {0x35, 0xda},
    {0x22, 0x1a},
    {0x37, 0xc3},
    {0x23, 0x00},
    {0x34, 0xc0},
    {0x06, 0x88},
    {0x07, 0xc0},
    {0x0d, 0x87},
    {0x0e, 0x41},
    {0x42, 0x03},
    {0x4c, 0x00},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xc0, 0x64},
    {0xc1, 0x4b},
    {0x8c, 0x00},
    {0x51, 0xc8},
    {0x52, 0x96},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x86, 0x3d},
    {0x50, 0x80},
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0x51, 0xc8},
    {0x52, 0x96},
    {0x53, 0x00},
    {0x54, 0x00},
    {0x55, 0x00},
    {0x57, 0x00},
    {0x5a, 0xa0},
    {0x5b, 0x78},
    {0x5c, 0x00},
    {0xff, 0x01},  // BANK_SEL = BANK_SENSOR
    {0x11, 0x87},  // CLKRC (clock, replaceable)
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xd3, 0x88},  // R_DVP_SP (clock, replaceable)
    {0x05, 0x00},
    {0x00, 0x05},  // delay 5ms
    {0xff, 0x00},  // BANK_SEL = BANK_DSP
    {0xe0, 0x04},
    {0xda, 0x09},  // IMAGE_MODE
    {0xd7, 0x03},
    {0xe1, 0x77},
    {0xe0, 0x00},
};
// 表エントリの読み出し。AVR では PROGMEM 配置のため、
// 表ポインタを直接デリファレンスせず、必ずこのアクセサか
// Ov2640TableReader 経由で読むこと。
inline Ov2640RegEntry ov2640_table_entry(const Ov2640RegEntry *table,
                                         uint16_t index) {
    Ov2640RegEntry entry;
#if defined(__AVR__)
    entry.reg = pgm_read_byte(&table[index].reg);
    entry.value = pgm_read_byte(&table[index].value);
#else
    entry = table[index];
#endif
    return entry;
}

struct Ov2640TableReader {
    const Ov2640RegEntry *table;
    Ov2640RegEntry operator()(uint16_t index) const {
        return ov2640_table_entry(table, index);
    }
};

// 共通初期化表の取得。count_out にはエントリ数を返す。
inline const Ov2640RegEntry *ov2640_common_table(uint16_t &count_out) {
    count_out = static_cast<uint16_t>(sizeof(kOv2640CommonTable) /
                                      sizeof(Ov2640RegEntry));
    return kOv2640CommonTable;
}

// モード表の取得。count_out にはエントリ数を返す。
inline const Ov2640RegEntry *ov2640_mode_table(Ov2640Mode mode,
                                               uint16_t &count_out) {
    switch (mode) {
        case Ov2640Mode::Dvp320x240Jpeg50fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv2640Dvp320x240Jpeg50fpsTable) /
                sizeof(Ov2640RegEntry));
            return kOv2640Dvp320x240Jpeg50fpsTable;
        case Ov2640Mode::Dvp320x240Yuv422Yuyv25fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv2640Dvp320x240Yuv422Yuyv25fpsTable) /
                sizeof(Ov2640RegEntry));
            return kOv2640Dvp320x240Yuv422Yuyv25fpsTable;
        case Ov2640Mode::Dvp240x240Rgb565Le25fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv2640Dvp240x240Rgb565Le25fpsTable) /
                sizeof(Ov2640RegEntry));
            return kOv2640Dvp240x240Rgb565Le25fpsTable;
        case Ov2640Mode::Dvp640x480Rgb565Le6fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv2640Dvp640x480Rgb565Le6fpsTable) /
                sizeof(Ov2640RegEntry));
            return kOv2640Dvp640x480Rgb565Le6fpsTable;
    }
    count_out = 0;
    return 0;
}

// クロック系エントリの差し替え指定 (XCLK 前提が崩れた場合用)。
// 既定は差し替えなし = 出典値のまま。差し替える場合はモード表内の
// CLKRC (sensor バンク 0x11) / R_DVP_SP (DSP バンク 0xD3) エントリの
// 値だけを置換して適用する。共通初期化表のクロック系エントリは
// 触らない (モード表側で最終値が決まるため)。
struct Ov2640ClockOverride {
    bool override_clkrc;
    uint8_t clkrc;
    bool override_r_dvp_sp;
    uint8_t r_dvp_sp;
    Ov2640ClockOverride()
        : override_clkrc(false), clkrc(0),
          override_r_dvp_sp(false), r_dvp_sp(0) {}
};

namespace detail {
// クロック系エントリを差し替えながら読む reader。
// バンク状態は bank ポインタ先で追跡する (reader は値渡しされる)。
struct Ov2640ClockOverrideReader {
    const Ov2640RegEntry *table;
    const Ov2640ClockOverride *override_;
    uint8_t *bank;
    Ov2640RegEntry operator()(uint16_t index) const {
        Ov2640RegEntry entry = ov2640_table_entry(table, index);
        if (entry.reg == Ov2640<int>::kRegBankSel) {
            *bank = entry.value;
        } else if (override_->override_clkrc &&
                   *bank == Ov2640<int>::kBankSensor &&
                   entry.reg == Ov2640<int>::kRegClkrc) {
            entry.value = override_->clkrc;
        } else if (override_->override_r_dvp_sp &&
                   *bank == Ov2640<int>::kBankDsp &&
                   entry.reg == Ov2640<int>::kRegRDvpSp) {
            entry.value = override_->r_dvp_sp;
        }
        return entry;
    }
};

// 出力サイズ設定 (出典: ov2640.c ov2640_set_outsize)。
// DSP バンクのズーム窓 (0x5A / 0x5B / 0x5C) を書き、RESET (0xE0) で
// 挟む。出典はバンク状態追跡で BANK_SEL を省略し得るが、ここでは
// 明示的に書く (等価)。
template <typename Transport>
bool ov2640_set_outsize(Ov2640<Transport> &sensor, uint16_t width,
                        uint16_t height) {
    const uint16_t outw = static_cast<uint16_t>(width / 4);
    const uint16_t outh = static_cast<uint16_t>(height / 4);
    uint8_t temp = static_cast<uint8_t>((outw >> 8) & 0x03);
    temp = static_cast<uint8_t>(temp | ((outh >> 6) & 0x04));
    return sensor.set_bank(Ov2640<Transport>::kBankDsp) &&
           sensor.write_reg(Ov2640<Transport>::kRegReset, 0x04) &&
           sensor.write_reg(0x5A, static_cast<uint8_t>(outw & 0xFF)) &&
           sensor.write_reg(0x5B, static_cast<uint8_t>(outh & 0xFF)) &&
           sensor.write_reg(0x5C, temp) &&
           sensor.write_reg(Ov2640<Transport>::kRegReset, 0x00);
}
} // namespace detail

// モード適用手順 (出典: ov2640.c ov2640_set_format)。
// 共通初期化表 → モード表 → 出力サイズ設定。
// sensor.begin() 済みであること。解像度・形式の変更は
// 本関数の再実行 (共通初期化からやり直す)。
// delay_fn は void(uint8_t ms) 相当の呼び出し可能型。
template <typename Transport, typename DelayFn>
bool ov2640_apply_mode(Ov2640<Transport> &sensor, Ov2640Mode mode,
                       DelayFn delay_fn,
                       const Ov2640ClockOverride &clock_override) {
    // 無効モードは副作用 (共通初期化表) の前に弾く
    uint16_t mode_count = 0;
    const Ov2640RegEntry *mode_table = ov2640_mode_table(mode, mode_count);
    if (!mode_table) return sensor.fail_with(Error::BadFormat);
    uint16_t common_count = 0;
    const Ov2640RegEntry *common = ov2640_common_table(common_count);
    Ov2640TableReader common_reader = {common};
    if (!sensor.apply_table_from(common_count, common_reader,
                                 delay_fn)) {
        return false;
    }
    // 共通初期化表の最終バンクは DSP。モード表の先頭で
    // BANK_SEL が書かれるため、初期値が効くのは差し替え判定のみ。
    uint8_t bank = Ov2640<Transport>::kBankDsp;
    detail::Ov2640ClockOverrideReader mode_reader = {
        mode_table, &clock_override, &bank};
    if (!sensor.apply_table_from(mode_count, mode_reader, delay_fn)) {
        return false;
    }
    const Ov2640ModeInfo info = ov2640_mode_info(mode);
    return detail::ov2640_set_outsize(sensor, info.width, info.height);
}

template <typename Transport, typename DelayFn>
bool ov2640_apply_mode(Ov2640<Transport> &sensor, Ov2640Mode mode,
                       DelayFn delay_fn) {
    const Ov2640ClockOverride no_override;
    return ov2640_apply_mode(sensor, mode, delay_fn, no_override);
}

// JPEG 品質設定 (出典: ov2640.c ov2640_set_jpeg_quality)。
// quality は 0..63 に丸め、DSP バンク QS (0x44) へ 63 - quality を
// 書く (QS 値が小さいほど高品質)。モード表の既定 QS は 0x11 で、
// 本関数は ov2640_apply_mode では呼ばれない (出典の set_format も
// 呼ばない)。JPEG モード適用後に必要なら明示的に呼ぶこと。
template <typename Transport>
bool ov2640_set_jpeg_quality(Ov2640<Transport> &sensor, int quality) {
    if (quality < 0) quality = 0;
    if (quality > 63) quality = 63;
    return sensor.write_reg_bank(
        Ov2640<Transport>::kBankDsp, Ov2640<Transport>::kRegQs,
        static_cast<uint8_t>(63 - quality));
}

} // namespace camerastream

#undef CAMERASTREAM_OV2640_TABLE_ATTR

#endif // CAMERASTREAM_OV2640_MODES_H
