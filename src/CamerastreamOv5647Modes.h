// CamerastreamOv5647Modes.h - OV5647 MIPI CSI-2 モード初期化表 (opt-in)
// Version 0.5.2
//
// 本ファイルのレジスタ表と AE target / banding filter 手順は
// Espressif esp_cam_sensor ドライバ由来で、Apache License 2.0 の
// もとで配布される。本体 LICENSE (Pinstream 系) とは別扱いであり、
// 全文は THIRD_PARTY_LICENSES/Apache-2.0.txt、帰属は NOTICE を参照。
//
// SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
// SPDX-License-Identifier: Apache-2.0
//
// 出典: espressif/esp-video-components
//   commit b539ccf5fa5e2add99dc13c5ae30372b4c502172
//   esp_cam_sensor/sensors/ov5647/private_include/
//     ov5647_settings.h (reset 表)
//     ov5647_mipi_2lane_24Minput_800x640_raw8_50fps.h
//     ov5647_mipi_2lane_24Minput_800x800_raw8_50fps.h
//     ov5647_mipi_2lane_24Minput_800x1280_raw8_50fps.h
//     ov5647_mipi_2lane_24Minput_1280x960_raw10_45fps.h
//     ov5647_mipi_2lane_24Minput_1920x1080_raw10_30fps.h
//   esp_cam_sensor/sensors/ov5647/ov5647.c
//     (set_format / set_AE_target / set_bandingfilter / get_sysclk 等)
//
// 変更点 (Apache-2.0 第4条(b)に基づく明記):
//   - 型名 ov5647_reginfo_t を camerastream::RegEntry に置換
//   - 定数式・マクロ値 (OV5647_8BIT_MODE 等) を数値へ評価して展開
//   - 番兵 OV5647_REG_DELAY / OV5647_REG_END を数値 0xeeee / 0xffff
//     として保持 (意味は CamerastreamOv5647.h の番兵規約と同じ)
//   - AVR では表を PROGMEM へ配置し、pgm_read 経由で読む形に変更
//   - 手順関数を C++ テンプレート化し、読み書き失敗時の扱いを
//     Camerastream の状態語彙 (sticky fail) に合わせた
//     (banding 計算ではゼロ除算回避のガードを追加)
//
// 前提: MIPI CSI-2 2lane、XCLK 24MHz 入力。DVP 用の表は出典に
// 無いため同梱しない (docs/OV5647_INIT_TABLE.md 参照)。
// 実機未検証: 表の正しさは出典ドライバの実績に依るもので、
// 本ライブラリでの実機確認はまだ行っていない。
#ifndef CAMERASTREAM_OV5647_MODES_H
#define CAMERASTREAM_OV5647_MODES_H

#include <stddef.h>
#include <stdint.h>

#include "CamerastreamOv5647.h"

// AVR では const 表が RAM を消費しないよう PROGMEM へ置く。
// 他アーキテクチャでは通常の const 配置 (未使用表はリンク時に落ちる)。
#if defined(__AVR__)
#include <avr/pgmspace.h>
#define CAMERASTREAM_OV5647_TABLE_ATTR PROGMEM
#else
#define CAMERASTREAM_OV5647_TABLE_ATTR
#endif

namespace camerastream {

// reset 表 (ov5647_mipi_reset_regs) (出典: ov5647_settings.h、終端番兵含む 5 エントリ)
static const RegEntry kOv5647MipiResetTable[] CAMERASTREAM_OV5647_TABLE_ATTR = {
    {0x0100, 0x00},  // enable sleep
    {0x0103, 0x01},
    {0xeeee, 0x0a},
    {0x4800, 0x01},  // Ensure streaming off to make `clock lane` go into LP-11 state.
    {0xffff, 0x00},
};

// 800x640 RAW8 50fps (出典: ov5647_mipi_2lane_24Minput_800x640_raw8_50fps.h、終端番兵含む 91 エントリ)
static const RegEntry kOv5647Mipi800x640Raw8_50fpsTable[] CAMERASTREAM_OV5647_TABLE_ATTR = {
    {0x3034, 0x18},  // set RAW format
    {0x3035, 0x41},  // system clk div
    {0x3036, 0x80},
    {0x303c, 0x11},
    {0x3106, 0xf5},
    {0x3821, 0x03},
    {0x3820, 0x41},
    {0x3827, 0xec},
    {0x370c, 0x0f},
    {0x3612, 0x59},
    {0x3618, 0x00},
    {0x5000, 0xff},
    {0x583e, 0xf0},  // LSC max gain
    {0x583f, 0x20},  // LSC min gain
    {0x5002, 0x41},
    {0x5003, 0x08},
    {0x5a00, 0x08},
    {0x3000, 0x00},
    {0x3001, 0x00},
    {0x3002, 0x00},
    {0x3016, 0x08},
    {0x3017, 0xe0},
    {0x3018, 0x44},
    {0x301c, 0xf8},
    {0x301d, 0xf0},
    {0x3a18, 0x00},
    {0x3a19, 0xf8},
    {0x3c01, 0x80},
    {0x3c00, 0x40},
    {0x3b07, 0x0c},
    {0x380c, 0x07},
    {0x380d, 0x68},
    {0x380e, 0x03},
    {0x380f, 0xd8},
    {0x3814, 0x31},
    {0x3815, 0x31},
    {0x3708, 0x64},
    {0x3709, 0x52},
    {0x3800, 0x01},
    {0x3801, 0xf4},
    {0x3802, 0x00},
    {0x3803, 0x00},
    {0x3804, 0x0a},
    {0x3805, 0x3f},
    {0x3806, 0x07},
    {0x3807, 0xa1},
    {0x3808, 0x03},
    {0x3809, 0x20},
    {0x380a, 0x02},
    {0x380b, 0x80},
    {0x3810, 0x00},
    {0x3811, 0x08},
    {0x3812, 0x00},
    {0x3813, 0x00},
    {0x3630, 0x2e},
    {0x3632, 0xe2},
    {0x3633, 0x23},
    {0x3634, 0x44},
    {0x3636, 0x06},
    {0x3620, 0x64},
    {0x3621, 0xe0},
    {0x3600, 0x37},
    {0x3704, 0xa0},
    {0x3703, 0x5a},
    {0x3715, 0x78},
    {0x3717, 0x01},
    {0x3731, 0x02},
    {0x370b, 0x60},
    {0x3705, 0x1a},
    {0x3f05, 0x02},
    {0x3f06, 0x10},
    {0x3f01, 0x0a},
    {0x3a08, 0x01},
    {0x3a09, 0x27},
    {0x3a0a, 0x00},
    {0x3a0b, 0xf6},
    {0x3a0d, 0x04},
    {0x3a0e, 0x03},
    {0x3a0f, 0x58},
    {0x3a10, 0x50},
    {0x3a1b, 0x58},
    {0x3a1e, 0x50},
    {0x3a11, 0x60},
    {0x3a1f, 0x28},
    {0x4001, 0x02},
    {0x4004, 0x02},
    {0x4000, 0x09},
    {0x4837, 0x28},
    {0x4050, 0x6e},
    {0x4051, 0x8f},
    {0xffff, 0x00},
};

// 800x800 RAW8 50fps (出典: ov5647_mipi_2lane_24Minput_800x800_raw8_50fps.h、終端番兵含む 91 エントリ)
static const RegEntry kOv5647Mipi800x800Raw8_50fpsTable[] CAMERASTREAM_OV5647_TABLE_ATTR = {
    {0x3034, 0x18},  // set RAW format
    {0x3035, 0x41},  // system clk div
    {0x3036, 0x80},
    {0x303c, 0x11},
    {0x3106, 0xf5},
    {0x3821, 0x03},
    {0x3820, 0x41},
    {0x3827, 0xec},
    {0x370c, 0x0f},
    {0x3612, 0x59},
    {0x3618, 0x00},
    {0x5000, 0xff},
    {0x583e, 0xf0},  // LSC max gain
    {0x583f, 0x20},  // LSC min gain
    {0x5002, 0x41},
    {0x5003, 0x08},
    {0x5a00, 0x08},
    {0x3000, 0x00},
    {0x3001, 0x00},
    {0x3002, 0x00},
    {0x3016, 0x08},
    {0x3017, 0xe0},
    {0x3018, 0x44},
    {0x301c, 0xf8},
    {0x301d, 0xf0},
    {0x3a18, 0x00},
    {0x3a19, 0xf8},
    {0x3c01, 0x80},
    {0x3c00, 0x40},
    {0x3b07, 0x0c},
    {0x380c, 0x07},
    {0x380d, 0x68},
    {0x380e, 0x03},
    {0x380f, 0xd8},
    {0x3814, 0x31},
    {0x3815, 0x31},
    {0x3708, 0x64},
    {0x3709, 0x52},
    {0x3800, 0x01},
    {0x3801, 0xf4},
    {0x3802, 0x00},
    {0x3803, 0x00},
    {0x3804, 0x0a},
    {0x3805, 0x3f},
    {0x3806, 0x07},
    {0x3807, 0xa1},
    {0x3808, 0x03},
    {0x3809, 0x20},
    {0x380a, 0x03},
    {0x380b, 0x20},
    {0x3810, 0x00},
    {0x3811, 0x08},
    {0x3812, 0x00},
    {0x3813, 0x00},
    {0x3630, 0x2e},
    {0x3632, 0xe2},
    {0x3633, 0x23},
    {0x3634, 0x44},
    {0x3636, 0x06},
    {0x3620, 0x64},
    {0x3621, 0xe0},
    {0x3600, 0x37},
    {0x3704, 0xa0},
    {0x3703, 0x5a},
    {0x3715, 0x78},
    {0x3717, 0x01},
    {0x3731, 0x02},
    {0x370b, 0x60},
    {0x3705, 0x1a},
    {0x3f05, 0x02},
    {0x3f06, 0x10},
    {0x3f01, 0x0a},
    {0x3a08, 0x01},
    {0x3a09, 0x27},
    {0x3a0a, 0x00},
    {0x3a0b, 0xf6},
    {0x3a0d, 0x04},
    {0x3a0e, 0x03},
    {0x3a0f, 0x58},
    {0x3a10, 0x50},
    {0x3a1b, 0x58},
    {0x3a1e, 0x50},
    {0x3a11, 0x60},
    {0x3a1f, 0x28},
    {0x4001, 0x02},
    {0x4004, 0x02},
    {0x4000, 0x09},
    {0x4837, 0x14},
    {0x4050, 0x6e},
    {0x4051, 0x8f},
    {0xffff, 0x00},
};

// 800x1280 RAW8 50fps (出典: ov5647_mipi_2lane_24Minput_800x1280_raw8_50fps.h、終端番兵含む 99 エントリ)
static const RegEntry kOv5647Mipi800x1280Raw8_50fpsTable[] CAMERASTREAM_OV5647_TABLE_ATTR = {
    {0x3034, 0x18},
    {0x3035, 0x41},
    {0x3036, 0x80},
    {0x303c, 0x11},
    {0x3106, 0xf5},
    {0x3820, 0x40},  //flip, binning
    {0x3821, 0x03},  //mirror, binning
    {0x3822, 0x11},
    {0x3827, 0xec},
    {0x370c, 0x0f},
    {0x3612, 0x59},
    {0x3618, 0x00},
    {0x5025, 0x01},
    {0x5003, 0x08},
    {0x5a00, 0x08},
    {0x3000, 0x00},
    {0x3001, 0x00},
    {0x3002, 0x00},
    {0x3016, 0x08},
    {0x3017, 0xe0},
    {0x3018, 0x44},
    {0x301c, 0xf8},
    {0x301d, 0xf0},
    {0x3a18, 0x00},
    {0x3a19, 0xf8},
    {0x3c00, 0x40},
    {0x3b07, 0x08},
    {0x3800, 0x02},
    {0x3801, 0x00},
    {0x3802, 0x00},
    {0x3803, 0xf8},
    {0x3804, 0x0a},
    {0x3805, 0x3d},
    {0x3806, 0x06},
    {0x3807, 0x9f},
    {0x3808, 0x03},
    {0x3809, 0x20},
    {0x380a, 0x05},
    {0x380b, 0x00},
    {0x380c, 0x09},
    {0x380d, 0x5a},
    {0x380e, 0x06},
    {0x380f, 0xc4},
    {0x350c, 0x00},
    {0x350d, 0xff},
    {0x3814, 0x11},
    {0x3815, 0x11},
    {0x3a1b, 0xa0},
    {0x3a0f, 0x8e},
    {0x3a10, 0x60},
    {0x3a1e, 0x50},
    {0x3a11, 0xf9},
    {0x3a1f, 0xc0},
    {0x3a14, 0x00},  // gain celling
    {0x3a15, 0x40},
    {0x3a18, 0x00},  // gain celling
    {0x3a19, 0x22},
    {0x5000, 0xff},  // LENC en
    {0x4001, 0x02},
    {0x4004, 0x04},
    {0x4007, 0x00},
    {0x3630, 0x2e},
    {0x3632, 0xe2},
    {0x3633, 0x23},
    {0x3634, 0x44},
    {0x3636, 0x06},
    {0x3620, 0x64},
    {0x3621, 0xe0},
    {0x3600, 0x37},
    {0x3704, 0xa0},
    {0x3703, 0x5a},
    {0x3715, 0x78},
    {0x3717, 0x01},
    {0x3731, 0x02},
    {0x370b, 0x60},
    {0x3705, 0x1a},
    {0x3f05, 0x02},
    {0x3f06, 0x10},
    {0x3f01, 0x0a},
    {0x3a08, 0x01},
    {0x3a09, 0x27},
    {0x3a0a, 0x00},
    {0x3a0b, 0xf6},
    {0x3a0d, 0x04},
    {0x3a0e, 0x03},
    {0x3a0f, 0x58},
    {0x3a10, 0x50},
    {0x3a1b, 0x58},
    {0x3a1e, 0x50},
    {0x3a11, 0x60},
    {0x3a1f, 0x28},
    {0x4000, 0x09},
    {0x4001, 0x02},
    {0x4004, 0x04},
    {0x4837, 0x28},
    {0x4050, 0x6e},
    {0x4051, 0x8f},
    {0x5903, 0xff},
    {0xffff, 0x00},
};

// 1280x960 RAW10 45fps (binning) (出典: ov5647_mipi_2lane_24Minput_1280x960_raw10_45fps.h、終端番兵含む 85 エントリ)
static const RegEntry kOv5647Mipi1280x960Raw10Binning45fpsTable[] CAMERASTREAM_OV5647_TABLE_ATTR = {
    {0x3034, 0x1a},
    {0x3035, 0x21},
    {0x3036, 0x6a},  //PLL multiplier
    {0x303c, 0x11},
    {0x3106, 0xf5},
    {0x3820, 0x01},  //horizontal, bit1: mirror, bit0: bining
    {0x3821, 0x03},  //vertical, bit1: flip, bit0: bining
    {0x3827, 0xec},
    {0x370c, 0x03},
    {0x3612, 0x59},
    {0x3618, 0x00},
    {0x5000, 0xff},  // LENC en
    {0x583e, 0xf0},  // max gain
    {0x583f, 0x40},  // min gain
    {0x5003, 0x08},
    {0x5a00, 0x08},
    {0x3000, 0x00},
    {0x3001, 0x00},
    {0x3002, 0x00},
    {0x3016, 0x08},
    {0x3017, 0xe0},
    {0x3018, 0x44},  //2 lane, MIPI
    {0x301c, 0xf8},
    {0x301d, 0xf0},
    {0x3a18, 0x03},  //gain_celling, max gain value
    {0x3a19, 0xff},  //gain_celling
    {0x3c00, 0x40},
    {0x3b07, 0x0c},
    {0x380c, 0x07},  //HTS = 0x768 = 1796
    {0x380d, 0x04},
    {0x380e, 0x04},  //VTS = 0x7b0 = 1093
    {0x380f, 0x45},
    {0x3814, 0x31},
    {0x3815, 0x31},
    {0x3808, 0x05},  //x output size = 1280, 1280 x 2 = 2560
    {0x3809, 0x00},
    {0x380a, 0x03},  //y output size = 960, 960 x 2 = 1920
    {0x380b, 0xc0},
    {0x3800, 0x00},  //x start 24
    {0x3801, 0x18},
    {0x3802, 0x00},  //y start 12
    {0x3803, 0x0c},
    {0x3804, 0x0a},  //x end = 0xa27 +1 = 2600, x size = 2600 - 24 = 1288 x 2 = 2576
    {0x3805, 0x27},
    {0x3806, 0x07},  //y end = 0x797+1 = 1944, y size = 1944 - 12 = 966 x 2 = 1932
    {0x3807, 0x97},
    {0x3811, 0x04},  //x offset: 4
    {0x3813, 0x02},  //y offset: 2
    {0x3630, 0x2e},
    {0x3632, 0xe2},
    {0x3633, 0x23},
    {0x3634, 0x44},
    {0x3636, 0x06},
    {0x3620, 0x64},
    {0x3621, 0xe0},
    {0x3600, 0x37},
    {0x3704, 0xa0},
    {0x3703, 0x5a},
    {0x3715, 0x78},
    {0x3717, 0x01},
    {0x3731, 0x02},
    {0x370b, 0x60},
    {0x3705, 0x1a},
    {0x3f05, 0x02},
    {0x3f06, 0x10},
    {0x3f01, 0x0a},
    {0x3a08, 0x01},
    {0x3a09, 0x28},
    {0x3a0a, 0x00},
    {0x3a0b, 0xf6},
    {0x3a0d, 0x08},
    {0x3a0e, 0x06},
    {0x3a0f, 0x58},
    {0x3a10, 0x50},
    {0x3a1b, 0x58},
    {0x3a1e, 0x50},
    {0x3a11, 0x60},
    {0x3a1f, 0x28},
    {0x4001, 0x02},
    {0x4004, 0x04},  //blc line number
    {0x4000, 0x09},
    {0x4837, 0x16},
    {0x4800, 0x24},
    {0x3212, 0xa0},
    {0xffff, 0x00},
};

// 1920x1080 RAW10 30fps (出典: ov5647_mipi_2lane_24Minput_1920x1080_raw10_30fps.h、終端番兵含む 86 エントリ)
static const RegEntry kOv5647Mipi1920x1080Raw10_30fpsTable[] CAMERASTREAM_OV5647_TABLE_ATTR = {
    {0x3034, 0x1a},
    {0x3035, 0x21},
    {0x3036, 0x62},  //PLL multiplier
    {0x303c, 0x11},  //plls_sys_div
    {0x3106, 0xf5},  //PLL clock divider
    {0x3821, 0x02},  //vertical, bit1: flip, bit0: bining
    {0x3820, 0x00},  //horizontal, bit1: mirror, bit0: bining
    {0x3827, 0xec},
    {0x370c, 0x03},
    {0x3612, 0x5b},
    {0x3618, 0x04},
    {0x5000, 0xff},  // LENC en
    {0x583e, 0xf0},  // max gain
    {0x583f, 0x4f},  // min gain
    {0x5003, 0x08},
    {0x5a00, 0x08},
    {0x3000, 0x00},
    {0x3001, 0x00},
    {0x3002, 0x00},
    {0x3016, 0x08},
    {0x3017, 0xe0},
    {0x3018, 0x44},  //2 lane, MIPI
    {0x301c, 0xf8},
    {0x301d, 0xf0},
    {0x3a18, 0x03},  //gain_celling, max gain value
    {0x3a19, 0xff},  //gain_celling
    {0x3c00, 0x40},
    {0x3b07, 0x0c},
    {0x380c, 0x08},  //HTS = 2271
    {0x380d, 0xdf},
    {0x380e, 0x04},  //VTS = 1199
    {0x380f, 0xaf},
    {0x3814, 0x11},  //horizontal subsampling
    {0x3815, 0x11},  //vertical subsampling
    {0x3708, 0x64},
    {0x3709, 0x12},
    {0x3808, 0x07},  //x output size: 1920
    {0x3809, 0x80},
    {0x380a, 0x04},  //y output size: 1080
    {0x380b, 0x38},
    {0x3800, 0x01},  //x start = 0x15c = 348
    {0x3801, 0x5c},
    {0x3802, 0x01},  //y start = 0x1b2 = 434
    {0x3803, 0xb2},
    {0x3804, 0x08},  //x end = 0x8e3 = 2275, x size = 2275 - 348 +1 = 1928
    {0x3805, 0xe3},
    {0x3806, 0x05},  //y end = 0x5f1 = 1521, y size = 1521 - 434 + 1 = 1088
    {0x3807, 0xf1},
    {0x3811, 0x04},  //x offset: 4
    {0x3813, 0x02},  //y offset: 2
    {0x3630, 0x2e},
    {0x3632, 0xe2},
    {0x3633, 0x23},
    {0x3634, 0x44},
    {0x3636, 0x06},
    {0x3620, 0x64},
    {0x3621, 0xe0},
    {0x3600, 0x37},
    {0x3704, 0xa0},
    {0x3703, 0x5a},
    {0x3715, 0x78},
    {0x3717, 0x01},
    {0x3731, 0x02},
    {0x370b, 0x60},
    {0x3705, 0x1a},
    {0x3f05, 0x02},
    {0x3f06, 0x10},
    {0x3f01, 0x0a},
    {0x3a08, 0x01},  //AEC control, 50Hz step
    {0x3a09, 0x4b},
    {0x3a0a, 0x01},  //60Hz step
    {0x3a0b, 0x13},
    {0x3a0d, 0x04},
    {0x3a0e, 0x03},
    {0x3a0f, 0x58},
    {0x3a10, 0x50},
    {0x3a1b, 0x58},
    {0x3a1e, 0x50},
    {0x3a11, 0x60},
    {0x3a1f, 0x28},
    {0x4001, 0x02},
    {0x4004, 0x04},  //blc line number
    {0x4000, 0x09},
    {0x4837, 0x19},
    {0x4800, 0x24},
    {0xffff, 0x00},
};

// 表エントリの読み出し。AVR では PROGMEM から読む。
// ov5647_mode_table() が返すポインタを直接デリファレンスせず、
// 必ずこのアクセサか Ov5647TableReader 経由で読むこと。
inline RegEntry ov5647_table_entry(const RegEntry *table,
                                   uint16_t index) {
#if defined(__AVR__)
    RegEntry entry;
    entry.reg = pgm_read_word(&table[index].reg);
    entry.value = pgm_read_byte(&table[index].value);
    return entry;
#else
    return table[index];
#endif
}

// apply_table_from() 用 reader。
struct Ov5647TableReader {
    const RegEntry *table;
    RegEntry operator()(uint16_t index) const {
        return ov5647_table_entry(table, index);
    }
};

// モード表の取得。count_out には終端番兵を含むエントリ数を返す。
inline const RegEntry *ov5647_mode_table(Ov5647Mode mode,
                                         uint16_t &count_out) {
    switch (mode) {
        case Ov5647Mode::Mipi800x640Raw8_50fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv5647Mipi800x640Raw8_50fpsTable) /
                sizeof(RegEntry));
            return kOv5647Mipi800x640Raw8_50fpsTable;
        case Ov5647Mode::Mipi800x800Raw8_50fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv5647Mipi800x800Raw8_50fpsTable) /
                sizeof(RegEntry));
            return kOv5647Mipi800x800Raw8_50fpsTable;
        case Ov5647Mode::Mipi800x1280Raw8_50fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv5647Mipi800x1280Raw8_50fpsTable) /
                sizeof(RegEntry));
            return kOv5647Mipi800x1280Raw8_50fpsTable;
        case Ov5647Mode::Mipi1280x960Raw10Binning45fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv5647Mipi1280x960Raw10Binning45fpsTable) /
                sizeof(RegEntry));
            return kOv5647Mipi1280x960Raw10Binning45fpsTable;
        case Ov5647Mode::Mipi1920x1080Raw10_30fps:
            count_out = static_cast<uint16_t>(
                sizeof(kOv5647Mipi1920x1080Raw10_30fpsTable) /
                sizeof(RegEntry));
            return kOv5647Mipi1920x1080Raw10_30fpsTable;
    }
    count_out = 0;
    return 0;
}

// AE target 設定 (出典: ov5647.c ov5647_set_AE_target)。
// 既定値 0x50 は同ドライバの OV5647_AE_TARGET_DEFAULT。
template <typename Transport>
bool ov5647_set_ae_target(Ov5647<Transport> &sensor,
                          uint8_t target = 0x50) {
    int ae_low = target * 23 / 25;   // 0.92
    int ae_high = target * 27 / 25;  // 1.08
    if (ae_low > 255) ae_low = 255;
    if (ae_high > 255) ae_high = 255;
    int fast_high = ae_high << 1;
    if (fast_high > 255) fast_high = 255;
    const int fast_low = ae_low >> 1;
    return sensor.write_reg(0x3a0f, static_cast<uint8_t>(ae_high)) &&
           sensor.write_reg(0x3a10, static_cast<uint8_t>(ae_low)) &&
           sensor.write_reg(0x3a1b, static_cast<uint8_t>(ae_high)) &&
           sensor.write_reg(0x3a1e, static_cast<uint8_t>(ae_low)) &&
           sensor.write_reg(0x3a11, static_cast<uint8_t>(fast_high)) &&
           sensor.write_reg(0x3a1f, static_cast<uint8_t>(fast_low));
}

namespace detail {
// 分周マップの読み出し (AVR では PROGMEM 配置のため pgm_read 経由)。
inline uint8_t ov5647_map_entry(const uint8_t *map, uint8_t index) {
#if defined(__AVR__)
    return pgm_read_byte(&map[index]);
#else
    return map[index];
#endif
}

// PLL レジスタ読み戻しから sysclk (10kHz 単位) を求める。
// 出典: ov5647.c ov5647_get_sysclk。XCLK 24MHz 前提
// (xvclk = 24000000 / 10000)。
template <typename Transport>
bool ov5647_read_sysclk(Ov5647<Transport> &sensor, int32_t &sysclk_out) {
    static const uint8_t kPreDiv02xMap[16]
        CAMERASTREAM_OV5647_TABLE_ATTR = {
        2, 2, 4, 6, 8, 3, 12, 5, 16, 2, 2, 2, 2, 2, 2, 2};
    static const uint8_t kSdiv0Map[16]
        CAMERASTREAM_OV5647_TABLE_ATTR = {
        16, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    static const uint8_t kPllRdivMap[2]
        CAMERASTREAM_OV5647_TABLE_ATTR = {1, 2};
    static const uint8_t kBitDiv2xMap[16]
        CAMERASTREAM_OV5647_TABLE_ATTR = {
        2, 2, 2, 2, 2, 2, 2, 2, 4, 2, 5, 2, 2, 2, 2, 2};
    static const uint8_t kSclkDivMap[4]
        CAMERASTREAM_OV5647_TABLE_ATTR = {1, 2, 4, 1};
    // AVR (int=16bit) でも溢れないよう int32_t で計算する
    // (vco は表値で 235200、sysclk*100 は約235万になる)。
    const int32_t xvclk = 2400;
    uint8_t temp = 0;
    if (!sensor.read_reg(0x3037, temp)) return false;
    const int32_t pre_div02x =
        ov5647_map_entry(kPreDiv02xMap, temp & 0x0f);
    const int32_t pll_rdiv =
        ov5647_map_entry(kPllRdivMap, (temp >> 4) & 0x01);
    if (!sensor.read_reg(0x3036, temp)) return false;
    const int32_t div_cnt7b = temp;
    const int32_t vco = xvclk * 2 / pre_div02x * div_cnt7b;
    if (!sensor.read_reg(0x3035, temp)) return false;
    const int32_t sdiv0 = ov5647_map_entry(kSdiv0Map, temp >> 4);
    if (!sensor.read_reg(0x3034, temp)) return false;
    const int32_t bit_div2x =
        ov5647_map_entry(kBitDiv2xMap, temp & 0x0f);
    if (!sensor.read_reg(0x3106, temp)) return false;
    const int32_t sclk_div =
        ov5647_map_entry(kSclkDivMap, (temp >> 2) & 0x03);
    sysclk_out = vco * 2 / sdiv0 / pll_rdiv / bit_div2x / sclk_div;
    return true;
}

template <typename Transport>
bool ov5647_read_u16(Ov5647<Transport> &sensor, uint16_t reg,
                     int32_t &value_out) {
    uint8_t hi = 0, lo = 0;
    if (!sensor.read_reg(reg, hi)) return false;
    if (!sensor.read_reg(static_cast<uint16_t>(reg + 1), lo)) {
        return false;
    }
    value_out = (static_cast<int32_t>(hi) << 8) + lo;
    return true;
}
} // namespace detail

// banding filter 設定 (出典: ov5647.c ov5647_set_bandingfilter)。
// モード表適用後に呼ぶこと (HTS/VTS/PLL を読み戻して計算する)。
// 出典版は読み書き結果を無視する箇所があるが、ここでは失敗を
// sticky fail として伝播し、ゼロ除算になる値では書かずに失敗する。
template <typename Transport>
bool ov5647_set_banding_filter_mipi(Ov5647<Transport> &sensor) {
    int32_t sysclk = 0, hts = 0, vts = 0;
    if (!detail::ov5647_read_sysclk(sensor, sysclk)) return false;
    if (!detail::ov5647_read_u16(sensor, 0x380c, hts)) return false;
    if (!detail::ov5647_read_u16(sensor, 0x380e, vts)) return false;
    if (sysclk <= 0 || hts <= 0 || vts <= 4) {
        return sensor.fail_with(Error::BadFormat);
    }
    // 60Hz
    const int32_t band_step60 = sysclk * 100 / hts * 100 / 120;
    // 50Hz
    const int32_t band_step50 = sysclk * 100 / hts;
    if (band_step60 <= 0 || band_step50 <= 0) {
        return sensor.fail_with(Error::BadFormat);
    }
    const int32_t max_band60 = (vts - 4) / band_step60;
    const int32_t max_band50 = (vts - 4) / band_step50;
    return sensor.write_reg(
               0x3a0a, static_cast<uint8_t>(band_step60 >> 8)) &&
           sensor.write_reg(
               0x3a0b, static_cast<uint8_t>(band_step60 & 0xff)) &&
           sensor.write_reg(0x3a0d,
                            static_cast<uint8_t>(max_band60)) &&
           sensor.write_reg(
               0x3a08, static_cast<uint8_t>(band_step50 >> 8)) &&
           sensor.write_reg(
               0x3a09, static_cast<uint8_t>(band_step50 & 0xff)) &&
           sensor.write_reg(0x3a0e,
                            static_cast<uint8_t>(max_band50));
}

// モード適用手順 (出典: ov5647.c ov5647_set_format)。
// reset 表 → モード表 → AE target → banding filter → stream off。
// sensor.begin() 済みであること。開始は set_streaming_mipi(true)。
// delay_fn は void(uint8_t ms) 相当の呼び出し可能型。
template <typename Transport, typename DelayFn>
bool ov5647_apply_mode_mipi(Ov5647<Transport> &sensor, Ov5647Mode mode,
                            DelayFn delay_fn) {
    // 無効モードは副作用 (reset 表) の前に弾く
    uint16_t mode_count = 0;
    const RegEntry *mode_table = ov5647_mode_table(mode, mode_count);
    if (!mode_table) return sensor.fail_with(Error::BadFormat);
    Ov5647TableReader reset_reader = {kOv5647MipiResetTable};
    const uint16_t reset_count = static_cast<uint16_t>(
        sizeof(kOv5647MipiResetTable) / sizeof(RegEntry));
    if (!sensor.apply_table_from(reset_count, reset_reader, delay_fn)) {
        return false;
    }
    Ov5647TableReader mode_reader = {mode_table};
    if (!sensor.apply_table_from(mode_count, mode_reader, delay_fn)) {
        return false;
    }
    if (!ov5647_set_ae_target(sensor)) return false;
    if (!ov5647_set_banding_filter_mipi(sensor)) return false;
    return sensor.set_streaming_mipi(false);
}

} // namespace camerastream

#undef CAMERASTREAM_OV5647_TABLE_ATTR

#endif // CAMERASTREAM_OV5647_MODES_H
