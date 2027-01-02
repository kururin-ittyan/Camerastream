# Camerastream

[English](README.en.md)

Version **0.5.2**

> **実機未検証**: 全構成（Nano/Uno + FIFO モジュール、
> XIAO ESP32-S3 Sense、ESP32-P4 + OV5647 CSI）とも実機確認は
> 未実施です。ホストテストと実コンパイル（Nano / XIAO / P4）と
> CI までが検証範囲で、配線・タイミング・実センサー挙動は
> 未保証です。「検証状況」節を必ず読んでください。

DVP / MIPI CSI-2 カメラを Stream シリーズの流儀で扱う、
C++11 ヘッダオンリーの Arduino 向けライブラリ。
中核は**フルフレームバッファを持たない行ストリーム処理**で、
キャプチャが行を1行ずつ供給し、sink がその場で統計・切り出し・
変換して捨てる。保持するのは行バッファと固定長統計だけなので、
SRAM 2KB の Arduino Nano classic / Uno R3 でも
（FIFO モジュール経由等の行供給があれば）統計処理が回る。
動的確保なし、仮想関数なし、コンパイル時定数集約。


## ボード別にできること（決定的に違う）

ボードごとにできることが決定的に違う。要点:

- **Arduino Nano classic / Uno R3**: CSI 直接受信は不可、フレーム
  保持も不可（QQVGA RGB565 でも 38.4KB > SRAM 2KB）。
  FIFO モジュール経由の行ストリーム処理か SCCB 制御のみ。
  レベル変換必須。
- **ESP32 / S2 / S3**: DVP のみ（esp32-camera）。CSI は無い。
  第一候補実機は **XIAO ESP32-S3 Sense**
  （OV2640 同梱、ESP32-S3 の DVP 直結、esp32-camera 対応）。
  OV2640 の制御は esp32-camera 側に任せ、本層は行処理を担う。
- **ESP32-P4**: MIPI-CSI＋DVP 両対応。OV5647 の RPi Camera v1
  モジュール（CSI のみ露出）を繋げるのは P4 だけ。
  公式 ESP_Video ライブラリ（esp_video / esp_cam_sensor）経由の
  アダプタを 0.5.0 で実装し、P4 実コンパイルまで確認済み
  （実機未実施）。配線・ケーブル向き・XCLK 問題は
  後述の「配線と手順」参照。

## 構成

| ファイル | 内容 |
| :--- | :--- |
| `src/Camerastream.h` | コア。フレーム記述、行ストリーム処理、ROI/ダウンサンプル/グレースケール変換/しきい値/ヒストグラム/平均輝度/差分要約、キャプチャ概念 |
| `src/CamerastreamOv5647.h` | OV5647 SCCB 制御（ID照合、standby/stream、レジスタ表適用機構・番兵規約、モード情報・帯域計算） |
| `src/CamerastreamOv5647Modes.h` | opt-in。OV5647 MIPI CSI-2 モード初期化表5件＋reset 表＋AE/banding 手順（Espressif esp_cam_sensor 由来、Apache-2.0。`NOTICE` 参照） |
| `src/CamerastreamOv2640.h` | OV2640 SCCB 制御（ID照合、バンク切替、レジスタ表適用機構・遅延番兵規約、モード情報） |
| `src/CamerastreamOv2640Modes.h` | opt-in。OV2640 DVP モード初期化表（共通初期化＋4モード、Espressif esp_cam_sensor 由来、Apache-2.0。`NOTICE` 参照） |
| `src/CamerastreamArduChip.h` | opt-in。ArduCAM-Mini 系 FIFO モジュールの ArduChip 制御（センサー非依存、非ブロッキングキャプチャ、行/チャンク読み出し、Traits で世代差吸収） |
| `src/CamerastreamArduChipArduinoSpi.h` | opt-in。ArduChip 用 Arduino SPI 輸送（mode 0、8MHz 上限、CS 制御） |
| `src/CamerastreamEsp32Dvp.h` | opt-in。esp32-camera の fb を行ストリームへ写像する DVP アダプタ |
| `src/CamerastreamEspVideo.h` | opt-in。公式 ESP_Video（esp_video / ISP）のフレームを行ストリームへ写像するアダプタ。主対象は ESP32-P4 MIPI CSI-2（RPi Camera v1 / OV5647） |
| `tests/host_test.cpp` | ホストテスト（モック行供給・モック SCCB / SPI） |
| `tests/adapter_syntax_test.cpp` | ESP32 アダプタのモック構文確認 |
| `examples/CameraCoreMockNano/` | Nano 向けコア＋モック例（OV5647 モード表と ArduChip FIFO のモック適用含む） |
| `examples/CameraEsp32DvpBasic/` | XIAO ESP32-S3 Sense 実ピン配置で `esp_camera_init()` する ESP32 DVP 例（QVGA RGB565） |
| `examples/CameraEsp32P4CsiOv5647/` | ESP32-P4 + ESP_Video で MIPI CSI-2（OV5647）を受け、ISP RGB565 を行統計する例（公開リポジトリの CI 対象、開発リポジトリの CI では対象外） |

## API 要点

```cpp
using namespace camerastream;

// キャプチャ型 (モック / FIFO SPI / ESP32 fb 等) を差し替える
Camera<MyCapture> camera(capture);
uint8_t row_buf[320 * 2];
uint8_t gray_buf[320];

// ROI + 間引きで平均輝度・ヒストグラムを取る (フレーム保持なし)
RoiStatsSink sink(Roi(0, 0, 320, 240), 4, gray_buf, sizeof(gray_buf));
if (!camera.capture_to(sink, row_buf, sizeof(row_buf))) {
    // camera.last_error() で Capture / BadFormat / SinkRejected を区別
    camera.clear();  // 回復は明示的に
}
uint8_t mean = sink.stats.mean();
```

- 状態語彙は他 Stream と統一: good/fail、sticky、`clear()` は
  状態のみ。失敗時もフレーム解放（`end_frame()`）は保証する。
- ピクセル形式: RGB565 / YUV422（YUYV）/ Gray8 / Raw8 / JPEG。
  JPEG は素通し（デコードしない）。Raw8 はベイヤー生値のまま
  統計対象にする（色復元はしない）。
- 統計は固定長: 16階調ヒストグラム（AVR 向け）と 256階調
  （opt-in、1KB あるので AVR では原則使わない）。
- フレーム間差分は要約統計のみ。前フレーム全体はコアが保持せず、
  前フレーム行は呼び出し側/バックエンドが供給する。
- OV5647 制御は ID 照合（0x300A=0x56 / 0x300B=0x47）を通らない
  限り設定を書かない。初期化表は
  `CamerastreamOv5647Modes.h`（opt-in）に同梱する。
  Espressif esp_cam_sensor（Apache-2.0）由来の MIPI CSI-2 2lane /
  XCLK 24MHz 用5モード（800x640 / 800x800 / 800x1280 RAW8 50fps、
  1280x960 RAW10 45fps binning、1920x1080 RAW10 30fps）で、
  `ov5647_apply_mode_mipi(sensor, mode, delay_fn)` が
  reset 表 → モード表 → AE target → banding filter → stream off
  まで行う。開始は `set_streaming_mipi(true)`。
  AVR では表は PROGMEM 配置で RAM を消費しない。表を直接参照
  しないモードはリンク時に落ちるが、`apply_mode` 経由では
  switch が全表を参照するため全表が残り得る。
- OV2640 制御は ID 照合（sensor バンク 0x0A=0x26）を通らない
  限り設定を書かない（照合前にバンク切替の1書き込みだけ行う）。初期化表は
  `CamerastreamOv2640Modes.h`（opt-in）に同梱する。
  Espressif esp_cam_sensor（Apache-2.0）由来の DVP 8bit /
  XCLK 20MHz 用で、共通初期化表（160エントリ）＋
  320x240 JPEG 50fps / 320x240 YUV422 YUYV 25fps /
  240x240 RGB565 LE 25fps / 640x480 RGB565 LE 6fps。
  `ov2640_apply_mode(sensor, mode, delay_fn)` が共通初期化表 →
  モード表 → 出力サイズ設定まで行う。QVGA RGB565 の完成表は
  出典に無いため同梱せず、RGB565 行統計は 240x240 表で代替する。
  ArduCAM-Mini モジュール内蔵 XCLK の周波数は公式資料で未確認で、
  20MHz 前提と違う場合はクロック系エントリ（CLKRC / R_DVP_SP）を
  `Ov2640ClockOverride` で差し替える。JPEG 品質は
  `ov2640_set_jpeg_quality`（opt-in、既定では呼ばれない）。
  AVR では表は PROGMEM 配置で RAM を消費しない。表を直接参照
  しないモードはリンク時に落ちるが、`apply_mode` 経由では
  switch が全表を参照するため全表が残り得る。
- ArduChip FIFO バックエンド（`CamerastreamArduChip.h`、opt-in）は
  センサー初期化表を持たず、形式・寸法は利用者が `FrameDesc` で
  渡す。`begin()` の TEST1 疎通を通らない限り操作を受け付けず、
  `capture_start(desc)` → `capture_done()` ポーリング
  （または `capture_wait`）→ `read_row`（方式B: 行ごとに
  バースト再開して CS 解放）/ `read_to`（JPEG 素通し sink）で
  読む。状態外操作は sticky fail で、回復は `clear()` →
  `flush()`。モジュール世代差（FIFO 容量・先頭ダミーバイト・
  複数枚/巻き戻し/低電力）は Traits のコンパイル時定数で受け、
  要実機確認のビットも差し替え可能な定数にしてある
  （VSYNC 極性はマスクを非 0 に差し替えると `begin()` で TIM
  レジスタへ実際に適用される。既定マスク 0 では触らない）。
  コア接続は `make_arduchip_capture(...)` アダプタ経由で
  `Camera` にそのまま繋がる。
- ESP32-P4 CSI 経路（`CamerastreamEspVideo.h`、opt-in）では
  センサー初期化は esp_cam_sensor の OV5647 ドライバが行う。
  同梱 OV5647 表を同じセンサーへ二重適用しないこと
  （SCCB 競合）。ISP 変換後の RGB565 / GRAY8、RAW8 生値統計、
  YUV422_YUYV、JPEG 素通しに対応し、RAW10 は未対応として弾く
  （統計には ISP 変換形式を使う）。モジュールは XCLK 内蔵
  （純正 v1 は 25MHz）で、表の 24MHz 前提との差は実機判定項目。
- ESP32 DVP アダプタ（`CamerastreamEsp32Dvp.h`、opt-in）と
  ESP_Video アダプタは、非 JPEG フレームのバイト長が高さで
  割り切れない場合（最終行パディング省略等で stride を
  推定できない構成）は fb / バッファを返却して
  `begin_frame` が失敗する。stride パディング自体は吸収する。
  前フレーム保持中に `begin_frame` を呼んだ場合も、前フレームを
  返却して失敗する（失敗時は解放済み、という契約に統一）。
- レジスタ表の番兵規約: OV5647 は `reg == 0xeeee` が `value` ms
  の遅延、`reg == 0xffff` が終端。OV2640 は出典どおり
  `reg == 0x00` が `value` ms の遅延で、終端番兵は無く件数管理。
  どちらも遅延関数付き `apply_table` でのみ有効で、なし版は
  `Error::BadFormat` で失敗する。ユーザー表にも同じ規約を使える。

## XIAO ESP32-S3 Sense ピン配置の出典

`examples/CameraEsp32DvpBasic/` のピン配置は Seeed Studio 公式
Wiki に基づく。

- カメラスロット占有 GPIO 表（XMCLK=10、DVP_Y2..Y9、PCLK=13、
  VSYNC=38、HREF=47、CAM_SCL=39、CAM_SDA=40）:
  https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/
- PWDN / RESET はカメラスロットの 14 GPIO に含まれず、Seeed 公式
  サンプルでも `-1`（未接続）:
  https://wiki.seeedstudio.com/tinyml_course_Image_classification_project/

PSRAM の有効化（OPI PSRAM）が必須。フレームバッファは
`CAMERA_FB_IN_PSRAM` に置く。

## 検証状況（層を分けて、0.5.2 時点）

ホスト checks 数は 0.5.2 での実測。②の Flash / RAM 実測値は
0.5.0 時点のもので、0.5.2 では実コア再測していない。

- ①ホスト: **3430 checks 全通過**（ROI/ダウンサンプル/変換既知値、
  しきい値、ヒストグラム、平均輝度、差分、フレームサイズと
  RAM 判定、OV5647 ID照合・不一致で書き込みなし・standby 遷移、
  状態 sticky、番兵規約、全5モードの書き込み列が
  reset表＋モード表＋AE＋banding＋stream off と一致すること、
  OV2640 ID照合・不一致で設定書き込みなし・バンク切替・
  遅延番兵規約・全4モードの書き込み列が共通初期化表＋
  モード表＋出力サイズ設定と一致すること・クロック差し替え・
  JPEG 品質、ArduChip の TEST1 疎通・状態遷移・状態外操作の
  sticky fail・
  CAP_DONE ポーリング・FIFO 長検証・行切り出しと CS 解放・
  先頭ダミー有無両 Traits・JPEG sink 分割渡し・
  巻き戻し/低電力/センサー電源のレジスタ列・回復経路・
  キャプチャ概念アダプタ）
  `g++ -std=c++11 -Wall -Wextra -Werror`、
  `bash tests/run_host_tests.sh`
- ①サニタイザ: ASan+UBSan **全通過**
  （`CAMERASTREAM_SANITIZE=1 bash tests/run_host_tests.sh`）
- ①アダプタ構文: モック esp_camera.h に対してコンパイル・実行確認
- ②Nano 実コンパイル: `examples/CameraCoreMockNano` 成功、
  **Flash 7,830B / RAM 742B**（arduino:avr 1.8.8、
  `arduino:avr:nano`、警告なし。OV5647 800x640 表と OV2640
  240x240 RGB565 表のモック適用、ArduChip モック SPI での
  1フレーム行統計、Arduino SPI 輸送の初期化込み）。
  OV2640 Modes ヘッダを include だけして未使用ならコアのみと
  同サイズ（Flash 1,480B / RAM 194B の最小スケッチで確認）で
  0 バイト。OV2640 表は PROGMEM 配置のため RAM を消費せず
  （1モード直接適用 Flash 2,498B / RAM 201B、全4モード
  `ov2640_apply_mode` Flash 3,156B / RAM 205B。RAM 差は
  モード配列等のコード分）、未使用モードはリンク時に落ちる。
  ArduChip / OV5647 Modes の未使用時 0 バイトは 0.3.0 / 0.2.0
  時点の実測（CHANGELOG 参照）
- ②ESP32 実コンパイル: `examples/CameraEsp32DvpBasic` 成功、
  **Flash 359,977B / RAM 35,212B**（ESP32 core 4.0.0、
  `esp32:esp32:XIAO_ESP32S3:PSRAM=opi`、警告なし）。
  `esp_camera_init()` は実ピン配置の実設定だが、証明できたのは
  実 `esp_camera.h` への API 互換とリンクまで。
  カメラ動作の確認ではない。Modes ヘッダ＋
  `ov5647_apply_mode_mipi`（モック SCCB）も同環境で
  実コンパイル成功（Flash 277,293B / RAM 23,276B、
  構文・リンクまで）。ArduChip＋Arduino SPI 輸送＋
  キャプチャ概念アダプタのスケッチも同環境でローカル
  実コンパイル成功（Flash 282,561B / RAM 23,564B、
  構文・リンクまで。CI 対象例には含めていない）。
  OV2640 Modes＋`ov2640_apply_mode` 全4モード（モック SCCB）も
  同環境でローカル実コンパイル成功（Flash 276,885B /
  RAM 22,508B、構文・リンクまで。CI 対象例には含めていない）
- ②ESP32-P4 実コンパイル: `examples/CameraEsp32P4CsiOv5647` 成功、
  **Flash 1,043,574B / RAM 30,360B**（ESP32 core 4.0.0、
  `esp32:esp32:esp32p4:PSRAM=enabled`、警告なし）。
  コア＋OV5647 表のみの最小スケッチも成功
  （Flash 334,596B / RAM 22,980B）。証明範囲は実
  `ESP_Video.h` への API 互換とリンクまでで、カメラ動作の
  確認ではない。core 4.0.0 の P4 向け prebuilt libs で
  OV5647 ドライバ有効（`CONFIG_CAMERA_OV5647`、既定
  RAW8 800x800 50fps、MIPI CSI デバイス・ISP 有効）も確認済み。
  P4 例は公開リポジトリの CI 対象（開発リポジトリの CI では
  対象外。ボード定義は esp32p4 汎用 + PSRAM 有効で固定）
- ③実機: **未実施**（全構成）

CI（`.github/workflows/`）でホストテスト（通常＋サニタイザ）と
Nano / XIAO ESP32-S3 実コンパイルを回す。公開リポジトリの CI
では P4 例の実コンパイルも回す（開発リポジトリの CI では
対象外）。

## やらないこと

- JPEG デコード、H.264、顔認識等の重い処理（deepstream 連携は
  将来課題。入力を間引きグレースケール統計に落とす所までが本層）
- ベイヤー色復元（デモザイク）、ISP 相当の画質処理
- 出典の無い初期化表の同梱（OV5647 DVP 用、OV2640 QVGA RGB565、
  OV5642 用など。出典のある表だけを同梱する）
- RAW10 アンパック行変換（統計には ISP 変換形式か RAW8 を使う。
  需要が出たらコアへ追加する）

## 実機確認手順（手元ハードウェア別、未実施）

1. **Nano/Uno + FIFO モジュール**（ArduCAM-Mini 系）:
   `ArduChipArduinoSpi` で TEST1 疎通 → SCCB でセンサー ID 照合
   （Mini-2MP なら `Ov2640::begin()`）→ `ov2640_apply_mode` で
   JPEG モード適用し素通しの長さと SOI/EOI 確認 → 240x240
   RGB565 / QVGA YUV422 で行統計の平均輝度が明暗で変わること →
   XCLK 前提（20MHz）の判定と先頭ダミー仕様・FIFO 長マスク等の
   要実機確認項目を潰す。レベル変換と電源を先に確認。
2. **XIAO ESP32-S3 Sense（第一候補）/ ESP32-CAM 系**:
   `CameraEsp32DvpBasic` で QVGA RGB565 の平均輝度が明暗で
   変わること、JPEG 素通しの長さ確認。
3. **ESP32-P4 + OV5647 CSI**（RPi Camera v1）:
   後述の配線注意どおり通電前にケーブル向き・CAM_IO0・SCCB を
   確認 → 公式例
   `mipi_csi_camera` で dequeue 確認 →
   `CameraEsp32P4CsiOv5647` 例で平均輝度の明暗変化 →
   XCLK 25/24MHz 判定（fps 実測・リンクエラー有無）→
   RGB565 バイト順確認。

## 配線と手順

### Nano / Uno + ArduCAM-Mini 系 FIFO モジュール

- SPI（mode 0、SCLK 最大 8MHz）と CS、SCCB（I2C）2線、電源。
  モジュールは 3.3V 系のため、5V ボードではレベル変換必須。
- センサー初期化は SCCB 側（Mini-2MP なら `Ov2640` +
  `ov2640_apply_mode`）、キャプチャと読み出しは ArduChip 側。
  世代差（FIFO 容量・先頭ダミーバイト有無）は Traits で選ぶ。
  既定 Traits は Mini-2MP（ダミー有り）で、Plus 実機に既定の
  まま使うと各行が1バイトずれるため必ず合わせること。
- 要実機確認: 先頭ダミー/再送仕様が方式B（行ごとバースト再開）
  で正しいか、FIFO 長マスク、GPIO_DIR ビット、VSYNC 極性、
  モジュール内蔵 XCLK 周波数（表前提 20MHz との整合）。

### XIAO ESP32-S3 Sense

- ピン配置は前節のとおり。PSRAM（OPI）有効化必須。
  センサー制御は esp32-camera 側に任せ、本層は行処理のみ。

### ESP32-P4 + Raspberry Pi Camera v1 (OV5647)

- 15ピン 1.0mm CSI FFC コネクタ付き P4 ボードが前提
  （例: ESP32-P4-Function-EV-Board、Waveshare Touch-LCD 系 /
  ESP32-P4-NANO。22ピン 0.5mm のボードは変換ケーブル要）。
- **ケーブルの接点面に注意**: EV-Board では RPi カメラ用に
  接点面が逆の FFC ケーブルが要る（BSP 例の注記）。
  逆挿しは pin 15 (3.3V) と pin 1 (GND) が入れ替わり短絡の
  危険があるため、通電前に pin 1 位置と導通を確認すること。
- モジュール電源は 3.3V のみ。pin 11 (CAM_IO0) は active-high
  電源イネーブルで、ボードが GPIO 駆動なら High + 20ms 待ち、
  3.3V 固定なら何もしない（例の `CAM_IO0_PIN`）。
- XCLK はモジュール内蔵（純正 v1 は 25MHz）で FFC にピンは無い。
  esp_cam_sensor 表の 24MHz 前提との差（+4.2%）がそのまま
  動くかは実機判定項目。pin 11/12 にクロックを注入しないこと。
- SCCB は EV-Board 公式例で SDA=GPIO7 / SCL=GPIO8。
  プルアップは 3.3V へ強め（1.5〜1.8kΩ 目安）が推奨。
- センサー初期化は esp_cam_sensor 側。同梱 OV5647 表を
  二重適用しないこと（SCCB 競合）。
- 例の Flash は約 1.04MB（既定パーティションの 79%）。
  実用時は大きめのパーティションスキームを検討すること。

## ライセンス

Pinstream と同じ Low Copyright Custom License v2.4
（`LICENSE`、名前のみ Camerastream に置換）。
ただし `src/CamerastreamOv5647Modes.h` と
`src/CamerastreamOv2640Modes.h` のみ Espressif 由来で
Apache License 2.0（帰属は `NOTICE`、全文は
`THIRD_PARTY_LICENSES/Apache-2.0.txt`。OV2640 側は
レジスタ定義元の OpenMV / MIT 併記も `NOTICE` に記録）。

## 参照

- Seeed Studio Wiki: Camera Usage for Sense Version
  https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/
- Espressif FAQ: カメラ対応チップと esp32-camera / esp-video
  https://docs.espressif.com/projects/esp-faq/en/latest/application-solution/camera-application.html
- esp_cam_sensor コンポーネント（OV5647 仕様）
  https://components.espressif.com/components/espressif/esp_cam_sensor/versions/2.4.0/readme
