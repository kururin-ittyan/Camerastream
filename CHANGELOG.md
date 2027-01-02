# Changelog

## 0.5.2 (2026-12-28) — 再 begin 失敗後の ID 照合迂回ほか Issue #3〜#6 修正

- Issue #3: OV5647 / OV2640 / ArduChip で、一度 `begin()` 成功後に
  ID 変化・疎通不良・輸送不良で再 `begin()` して失敗しても
  `begun` / Idle が残り、`clear()` だけで ID 再照合を迂回して
  設定書き込み・モード適用・キャプチャ開始が通っていた。再
  `begin()` の失敗時（fail 中の呼び出し含む）に `begun` を落とし
  （ArduChip は `NotBegun` へ）、`clear()` -> `begin()` 成功を
  通らない限り設定書き込みを止めるようにした。OV5647 は
  `streaming` も落とす。フレーム保持中の ArduChip `begin()`
  呼び出しは従来どおり `Capture` 失敗で、回復は
  `clear()` -> `flush()`。
- Issue #4: `Esp32DvpCapture` / `EspVideoCapture` で前フレーム
  保持中に `begin_frame` を呼ぶと、前フレームを保持したまま
  失敗し「失敗時は解放済み」契約と矛盾していた。前フレームを
  返却してから失敗するよう統一した（次フレームは再度
  `begin_frame` を呼ぶ）。
- Issue #5: ArduChip Traits の `kVsyncPolarityMask` /
  `kVsyncPolarityValue` が未使用で、差し替えても無言で無効
  だった。マスクが非 0 の場合に `begin()` が TEST1 疎通確認後に
  TIM レジスタの該当ビットへ適用するようした（他ビット保持、
  Value のマスク外ビットは無視。既定マスク 0 では従来どおり
  TIM に触らない）。
- Issue #6: P4 例の CI 対象可否の記述を実態に合わせた（公開
  リポジトリの CI 対象、開発リポジトリの CI では対象外。
  README 日英・P4 例・`docs/RPI_OV5647_ARDUINO.md`）。参照先の
  ない文書名参照を `docs/FEASIBILITY.md` /
  `docs/RPI_OV5647_ARDUINO.md` へ直した。
- 回帰テスト追加: ホスト 3372 -> 3430 checks（再 begin 失敗後の
  迂回不可と回復、VSYNC 極性の適用・既定無効・適用失敗）、
  アダプタ構文テスト（保持中 `begin_frame` の解放と再試行）。
- README 日英の検証状況を 0.5.2 時点へ更新（ホスト checks は
  実測、Flash / RAM 実測値は 0.5.0 時点のままである旨を明記）。

検証: ホスト 3430 checks 全通過（通常 + ASan/UBSan）、
アダプタ構文テスト通過。実機・実コア examples は未実施
（従来どおり全構成実機未検証）。

## 0.5.1 (2026-12-28) — DVP アダプタの割り切れない fb 長の拒否 (Issue #1)

- `src/CamerastreamEsp32Dvp.h`: 非 JPEG フレームで
  `fb_->len % desc.height != 0` の場合 (最終行パディング省略等で
  stride 推定がずれる構成) に、fb を返却して `begin_frame` が
  失敗するようした。ESP_Video アダプタ
  (`src/CamerastreamEspVideo.h`) の既存契約に統一。stride
  パディング自体の吸収は従来どおり。
- `tests/adapter_syntax_test.cpp`: 4x2 RGB565 で len=21 の
  拒否と fb 返却カウントの回帰テストを追加。
- README 日英に上記契約を明記。

検証: アダプタ構文テスト (モック esp_camera.h / ESP_Video.h)
通過。実機・実コア examples は未実施 (従来どおり全構成
実機未検証)。

## 0.5.0 (2026-12-22) — ESP32-P4 MIPI CSI-2 (RPi Camera v1 / OV5647) 経路

- 調査: Raspberry Pi Camera v1 (OV5647、15ピン CSI FFC) を
  Arduino で使う経路を比較し、第一候補を ESP32-P4
  (15ピン 1.0mm CSI コネクタ) + arduino-esp32 コア同梱の
  公式 ESP_Video ライブラリに確定 (`docs/RPI_OV5647_ARDUINO.md`)。
  Arduino 純正系は Portenta/GIGA/Nicla が CSI 受信 HW 無し、
  UNO Q は Linux 側のみ・OV5647 未対応。CSI→DVP 変換の
  既製品アダプタは無し。モジュールは XCLK 内蔵
  (純正 25MHz) で、esp_cam_sensor 表の 24MHz 前提との差は
  実機判定項目。
- `src/CamerastreamEspVideo.h` (opt-in、新規): ESP_Video
  (`esp_video` / esp_cam_sensor / ISP) のフレームバッファを
  行ストリーム概念へ写像するアダプタ `EspVideoCapture`。
  RGB565 / YUV422_YUYV / GRAY8 / RAW8 / JPEG (素通し) 対応、
  RAW10 等は未対応として弾く。stride パディング吸収。
  センサー初期化は esp_cam_sensor 側の仕事で、同梱 OV5647 表を
  二重適用しないこと (SCCB 競合) を明記。
- 例 `CameraEsp32P4CsiOv5647` (新規、CI 対象外):
  ESP32-P4-Function-EV-Board 配線前提 (SCCB SDA=GPIO7/SCL=GPIO8、
  CAM_IO0 は任意ピン) で ESP_Video 初期化 → ISP RGB565 →
  行統計。ケーブル接点向き等の注意を明記。
- コア: `RoiStatsSink` が ROI をフレーム範囲へ切り詰める
  ようにした (寸法がドライバ任せの構成で最大 ROI を張れる。
  範囲外読み防止)。
- ホスト用モック `tests/mock_esp32/ESP_Video.h` と
  アダプタ構文テスト拡張 (stride パディング、RAW10 拒否、
  JPEG 素通し、バッファ返却)。

- 公開前監査 (2026-12-22、実機未検証のまま公開する前提で
  実装を疑い直し、確定バグを修正。バージョンは公開前のため
  0.5.0 据え置き):
  - アダプタ: 無効 desc / 短い fb / null buf / JPEG 長0 で
    フレームバッファを返却せず保持し回復不能になる漏れを修正
    (Esp32Dvp / EspVideo)。Dvp の stride パディング吸収、
    EspVideo の割り切れない size 拒否と短い len 拒否。
  - コア: begin 成功後の desc 無効でも end_frame する契約に統一、
    Raw10 / 高さ0 JPEG / null バッファの空成功を BadFormat 化、
    ROI 空集合の無言成功を失敗化、統計の飽和凍結
    (巻き戻り防止)、threshold インプレース安全化、
    fits_in_ram の巻き戻り防止。
  - OV5647: banding/sysclk 計算を int32_t 化 (AVR 16bit int の
    オーバーフロー修正)、AE target 飽和、無効モードと
    banding ガードを副作用前に BadFormat + sticky fail 化
    (`fail_with` 追加)。OV2640 も無効モードを事前検証。
  - ArduChip: Mini-5MP-Plus の長さマスクを容量 8MiB と整合
    (0x7F -> 0xFF、要実機確認)、read_burst 後の行位置判定を
    bool 化、未初期化・Idle 失敗の回復を clear() のみに
    (flush 罠の解消)、write_reg 範囲検証、frames=0 拒否と
    複数枚設定時の capture_start 拒否、set_sensor_power の
    検証順序、capture_wait の回復待ち即時失敗。
    アダプタは失敗状態から同じ呼び出しで回復して続行し、
    last_chunk_bytes を capture_to 完了後も保持する。
  - 回帰テスト追加 (ホスト 3372 checks)。

検証: ホスト 3372 checks 全通過 (通常+ASan/UBSan)、
アダプタ構文テスト通過、Nano 実コンパイル成功
(例 Flash 7,830B / RAM 742B。ov5647_apply_mode_mipi +
ov2640_apply_mode 実体化スケッチも Flash 3,854B / RAM 201B)、
XIAO ESP32-S3 実コンパイル成功 (Flash 359,977B / RAM 35,212B)、
ESP32-P4 実コンパイル成功
(core 4.0.0、`esp32:esp32:esp32p4:PSRAM=enabled`、
例 Flash 1,043,574B / RAM 30,360B、警告なし)。
core 4.0.0 の P4 向け prebuilt libs で OV5647 ドライバ有効
(CONFIG_CAMERA_OV5647、既定 RAW8 800x800 50fps) を確認。

未検証: 実機全般 (実モジュールでの映像取得、ケーブル向き、
CAM_IO0 駆動、XCLK 25/24MHz 整合、RGB565 バイト順)、
RAW10 アンパック、OV5642 / OV5640 側の表。

## 0.4.0 (2026-12-22) — OV2640 DVP モード表の移植

- `src/CamerastreamOv2640.h`（新規）: OV2640 SCCB 制御バックエンド
  （8bit レジスタ Transport 概念、ID照合 sensor バンク
  0x0A=0x26・不一致では設定を書かない、バンク切替、表適用機構。
  遅延番兵は出典どおり `reg == 0x00`、終端番兵なし・件数管理。
  表エントリは専用2バイト型 `Ov2640RegEntry`）。
- `src/CamerastreamOv2640Modes.h`（opt-in、新規）: Espressif
  esp_cam_sensor（esp-video-components commit `3b68e4b`、
  Apache-2.0、レジスタ定義元 `ov2640_regs.h` の OpenMV / MIT
  併記は `NOTICE` に記録）由来の OV2640 DVP 8bit / XCLK 20MHz
  用初期化表。共通初期化表（160エントリ）＋ 320x240 JPEG
  50fps（70）/ 320x240 YUV422 YUYV 25fps（61）/ 240x240
  RGB565 LE 25fps（61）/ 640x480 RGB565 LE 6fps（63）。
  マクロ合成・定数式は機械的に展開し、エントリ列が出典表
  （マクロ展開後）と完全一致することを出典ヘッダの実コンパイル
  ダンプとの比較で確認済み。`ov2640_apply_mode` は共通初期化表 →
  モード表 → 出力サイズ設定（出典 `set_format` の順序）。
  クロック系エントリ（CLKRC / R_DVP_SP）は
  `Ov2640ClockOverride` で差し替え可能（既定は出典値）。
  JPEG 品質は `ov2640_set_jpeg_quality`（opt-in）。
  QVGA RGB565 の完成表は出典に無いため同梱せず、240x240 表で代替。
- 例 `CameraCoreMockNano` に OV2640 240x240 RGB565 表の
  モック適用を追加（CI の Nano 実コンパイル対象）。
- 方針文書 `docs/OV2640_INIT_TABLE.md` を実装済み状態へ更新
  （実機未確認、方針との差分を追記）。

検証: ホスト 3322 checks 全通過（通常＋ASan/UBSan）、
Nano 実コンパイル成功（例 Flash 7,434B / RAM 740B、
Modes include のみ未使用はコアのみと同サイズで 0 バイト、
表は PROGMEM 配置）、ESP32 core 4.0.0 / XIAO ESP32-S3
実コンパイル成功（構文・リンクまで）。

未検証: 実機全般（ArduCAM-Mini-2MP 実物での ID照合・初期化・
JPEG 素通し・行統計）、モジュール内蔵 XCLK 周波数と 20MHz
前提の整合、JPEG 表の HREF_VSYNC ビットと ArduChip 同期の整合、
OV5642 / OV5640 側の表、ESP32-P4 実コンパイル。

## 0.3.0 (2026-12-22) — ArduChip FIFO バックエンド

- `src/CamerastreamArduChip.h`（opt-in、新規）: ArduCAM-Mini 系
  FIFO モジュールの ArduChip 制御バックエンド（センサー非依存、
  初期化表は持たない）。SPI Transport 概念（duck typing）と
  モジュール世代差を受ける Traits（Mini-2MP / Mini-5MP-Plus、
  FIFO 容量・先頭ダミーバイト・複数枚/巻き戻し/低電力対応、
  要実機確認ビットは差し替え可能な定数）。
  `begin`（TEST1 疎通、不一致は `IdentityMismatch`）、
  非ブロッキング `capture_start` / `capture_done` と
  タイムアウト付き `capture_wait`、FIFO 長検証
  （固定長形式はフレームサイズ一致、JPEG は容量内のみ）、
  方式B（行ごとにバースト再開）の `read_row`、
  JPEG 素通しの `read_burst` / `read_to`（sink コールバック）、
  `rewind` / `set_low_power` / `set_sensor_power` /
  `set_capture_frames`。状態機械 Idle → Capturing → Ready →
  Reading → Idle、状態外操作は sticky fail、回復は
  `clear()` → `flush()`。コアのキャプチャ概念へのアダプタ
  `ArduChipCapture`（`make_arduchip_capture`）も同梱し、
  JPEG チャンク意味論（最終チャンク実バイト数取得）に対応。
- `src/CamerastreamArduChipArduinoSpi.h`（opt-in、新規）:
  Arduino SPI 向け輸送実装（mode 0、8MHz 上限、CS 制御と
  バースト保持、トランザクション境界管理）。
- 例 `CameraCoreMockNano` に ArduChip モック SPI での
  1フレーム行統計を追加（CI の Nano 実コンパイル対象）。
- 設計文書 `docs/FIFO_BACKEND.md` を実装済み状態へ更新
  （実機未確認、設計との差分を追記）。

未検証: 実機全般（ArduChip 実物での疎通・キャプチャ・
先頭ダミー仕様・要実機確認レジスタ）、センサー初期化表の出典
（OV2640 / OV5642）、ESP32-P4 実コンパイル。

## 0.2.0 (2026-12-22) — OV5647 MIPI モード表の移植

- `src/CamerastreamOv5647Modes.h`（opt-in、新規）: Espressif
  esp_cam_sensor（esp-video-components commit `b539ccf`、
  Apache-2.0）由来の OV5647 MIPI CSI-2 2lane / XCLK 24MHz 用
  モード表5件（800x640 / 800x800 / 800x1280 RAW8 50fps、
  1280x960 RAW10 45fps binning、1920x1080 RAW10 30fps）と
  reset 表を機械変換で移植。AE target / banding filter 手順も
  同ドライバから移植（`ov5647_apply_mode_mipi`）。
  AVR では表を PROGMEM 配置し、未使用モードはリンク時に落ちる。
  ライセンスは本体と分離（`NOTICE`、
  `THIRD_PARTY_LICENSES/Apache-2.0.txt`）。
- `src/CamerastreamOv5647.h`: 番兵規約（`0xeeee` 遅延 /
  `0xffff` 終端）を `apply_table` に実装。遅延関数付き
  オーバーロードと reader 経由の `apply_table_from`
  （PROGMEM 表用）を追加。`set_streaming_mipi`
  （0x4800 clock lane 制御込み）、`write_reg` / `read_reg` を追加。
- **破壊的変更**: `Ov5647Mode` enum を同梱表のある5モードへ整理
  （0.1.0 の Qvga / Vga 等の寸法だけの列挙子は廃止）。
  `ov5647_mode_desc(mode)` は形式引数なしになり、
  `ov5647_mode_info(mode)`（寸法・fps・bit数・binning）を追加。
- `src/Camerastream.h`: `PixelFormat::Raw10` を追加
  （パック形式のため `row_bytes()` は 0、`fits_in_ram` は
  判定不能で false）。
- 例 `CameraCoreMockNano` に OV5647 モード表のモック適用を追加
  （CI の Nano 実コンパイル対象に含まれる）。

未検証: 実機全般（表の実機動作含む）、ESP32-P4 実コンパイル。
DVP / FIFO 用の初期化表は出典が無いため同梱しない。

## 0.1.0 (2026-12-22) — 初期開発版

初期開発版。行ストリーム処理コア、OV5647 SCCB 制御、
ESP32 DVP アダプタ、ホストテストと CI を用意した。

- コア `src/Camerastream.h`: フルフレームバッファを持たない
  行ストリーム処理（ROI/間引き/グレースケール変換/しきい値/
  ヒストグラム/平均輝度/差分要約）、キャプチャ概念、
  good/fail sticky 状態語彙。C++11 ヘッダオンリー、動的確保なし。
- `src/CamerastreamOv5647.h`: OV5647 SCCB 制御（チップ ID 照合、
  不一致では書かない、standby/stream、レジスタ表適用機構、
  モード寸法・帯域計算）。初期化レジスタ表は同梱しない
  （出典のある表の移植が前提）。
- `src/CamerastreamEsp32Dvp.h`（opt-in）: esp32-camera の
  フレームバッファを行ストリームへ写像する DVP アダプタ。
- 例: `CameraCoreMockNano`（Nano 向けコア＋モック）、
  `CameraEsp32DvpBasic`（XIAO ESP32-S3 Sense 実ピン配置による
  `esp_camera_init()` 実設定、QVGA RGB565）。
- ホストテスト、CI（ホスト＋Nano/ESP32 実コンパイル）。
- LICENSE: Pinstream と同じ Low Copyright Custom License v2.4
  （名前のみ Camerastream に置換）。

未検証: 実機全般、ESP32-P4 実コンパイル、OV5647 初期化表の移植（0.2.0 で移植済み）。
