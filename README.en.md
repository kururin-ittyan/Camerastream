# Camerastream

[日本語](README.md)

Version **0.5.2**

> **Hardware verification pending**: no configuration
> (Nano/Uno + FIFO module, XIAO ESP32-S3 Sense,
> ESP32-P4 + OV5647 CSI) has been verified on real hardware yet.
> Verification covers host tests, real-core compiles
> (Nano / XIAO / ESP32-P4) and CI only. Wiring, timing and
> real-sensor behavior are not guaranteed. Read the
> "Verification status" section before use.

C++11 header-only Arduino library for DVP / MIPI CSI-2 cameras.
The core is **row-streaming without a full frame buffer**: a
capture supplies one row at a time and a sink computes
statistics, crops or converts on the spot and discards it.
Only a row buffer and fixed-size statistics are kept, so
statistics run even on an Arduino Nano classic / Uno R3
(SRAM 2KB) given a row source such as a FIFO module.
No dynamic allocation, no virtual functions, compile-time
configuration.

## What each board can do (decisively different)

- **Arduino Nano classic / Uno R3**: no CSI reception and no
  frame storage (even QQVGA RGB565 is 38.4KB > 2KB SRAM).
  Row streaming via a FIFO module, or SCCB control only.
  Level shifting is required.
- **ESP32 / S2 / S3**: DVP only (esp32-camera), no CSI.
  First hardware candidate is the **XIAO ESP32-S3 Sense**
  (bundled OV2640 wired to the ESP32-S3 DVP interface).
  Sensor control is left to esp32-camera; this layer does
  row processing.
- **ESP32-P4**: MIPI-CSI and DVP. Only the P4 can take the
  OV5647 Raspberry Pi Camera v1 module (CSI only).
  An adapter over the official ESP_Video library
  (esp_video / esp_cam_sensor) is included since 0.5.0 and
  compile-verified for the P4 (hardware not yet tested).
  See "Wiring" below for cable orientation and XCLK notes.

## Components

| File | Contents |
| :--- | :--- |
| `src/Camerastream.h` | Core: frame description, row streaming, ROI / downsampling / grayscale / threshold / histogram / mean brightness / frame-difference summary, capture concept |
| `src/CamerastreamOv5647.h` | OV5647 SCCB control (chip-ID check, standby/stream, register-table application with sentinel rules, mode info, bandwidth calculation) |
| `src/CamerastreamOv5647Modes.h` | Opt-in. Five OV5647 MIPI CSI-2 mode init tables + reset table + AE/banding procedures (from Espressif esp_cam_sensor, Apache-2.0; see `NOTICE`) |
| `src/CamerastreamOv2640.h` | OV2640 SCCB control (chip-ID check, bank switching, table application with delay sentinel, mode info) |
| `src/CamerastreamOv2640Modes.h` | Opt-in. OV2640 DVP mode init tables (common init + 4 modes, from Espressif esp_cam_sensor, Apache-2.0; see `NOTICE`) |
| `src/CamerastreamArduChip.h` | Opt-in. ArduChip control for ArduCAM-Mini class FIFO modules (sensor-independent, non-blocking capture, row/chunk readout, generation differences via Traits) |
| `src/CamerastreamArduChipArduinoSpi.h` | Opt-in. Arduino SPI transport for ArduChip (mode 0, 8MHz max, CS control) |
| `src/CamerastreamEsp32Dvp.h` | Opt-in. Maps esp32-camera frame buffers to the row stream |
| `src/CamerastreamEspVideo.h` | Opt-in. Maps official ESP_Video (esp_video / ISP) frames to the row stream; main target ESP32-P4 MIPI CSI-2 (RPi Camera v1 / OV5647) |
| `tests/host_test.cpp` | Host tests (mock row source, mock SCCB / SPI) |
| `tests/adapter_syntax_test.cpp` | Mock syntax check for the ESP32 adapters |
| `examples/CameraCoreMockNano/` | Nano core + mock example (includes OV5647/OV2640 table and ArduChip FIFO mock application) |
| `examples/CameraEsp32DvpBasic/` | ESP32 DVP example calling `esp_camera_init()` with the real XIAO ESP32-S3 Sense pinout (QVGA RGB565) |
| `examples/CameraEsp32P4CsiOv5647/` | ESP32-P4 + ESP_Video MIPI CSI-2 (OV5647) example, ISP RGB565 row statistics (in the public repository CI; not in the development repository CI) |

## API highlights

```cpp
using namespace camerastream;

// Swap the capture type (mock / FIFO SPI / ESP32 fb / ...)
Camera<MyCapture> camera(capture);
uint8_t row_buf[320 * 2];
uint8_t gray_buf[320];

// Mean brightness + histogram over an ROI with downsampling
// (no frame storage)
RoiStatsSink sink(Roi(0, 0, 320, 240), 4, gray_buf, sizeof(gray_buf));
if (!camera.capture_to(sink, row_buf, sizeof(row_buf))) {
    // camera.last_error(): Capture / BadFormat / SinkRejected
    camera.clear();  // recovery is explicit
}
uint8_t mean = sink.stats.mean();
```

- State vocabulary shared with the other Stream libraries:
  good/fail, sticky, `clear()` resets state only. Once
  `begin_frame` has succeeded, `end_frame()` is always called
  to release the frame.
- Pixel formats: RGB565 / YUV422 (YUYV) / Gray8 / Raw8 / JPEG.
  JPEG is passed through (never decoded). Raw8 is treated as
  raw Bayer values (no demosaicing). Raw10 rows are rejected
  by the core (use an ISP-converted format or Raw8).
- Fixed-size statistics: 16-bin histogram (for AVR) and
  256-bin (opt-in, 1KB, normally not for AVR). Accumulation
  saturates instead of wrapping; call `reset()` per frame
  for per-frame values.
- Frame difference is a summary only; the core never keeps
  the previous frame.
- OV5647 control writes no settings unless the chip-ID check
  (0x300A=0x56 / 0x300B=0x47) passes. The opt-in tables cover
  five MIPI CSI-2 2-lane / XCLK 24MHz modes
  (800x640 / 800x800 / 800x1280 RAW8 50fps,
  1280x960 RAW10 45fps binning, 1920x1080 RAW10 30fps);
  `ov5647_apply_mode_mipi(sensor, mode, delay_fn)` runs
  reset table, mode table, AE target, banding filter and
  stream off. Start with `set_streaming_mipi(true)`.
  On AVR the tables live in PROGMEM and cost no RAM.
- OV2640 control writes no settings unless the ID check
  (sensor bank 0x0A=0x26) passes (one bank-switch write
  happens before the check). The opt-in tables are DVP 8-bit /
  XCLK 20MHz: common init (160 entries) + 320x240 JPEG 50fps /
  320x240 YUV422 YUYV 25fps / 240x240 RGB565 LE 25fps /
  640x480 RGB565 LE 6fps. `ov2640_apply_mode` runs common
  init, mode table and output-size setup. No QVGA RGB565
  table exists in the source, so RGB565 row statistics use
  the 240x240 table. The ArduCAM-Mini module's internal XCLK
  frequency is unconfirmed in official documents; if it
  differs from 20MHz, override the clock entries
  (CLKRC / R_DVP_SP) via `Ov2640ClockOverride`.
  JPEG quality is `ov2640_set_jpeg_quality` (opt-in).
- The ArduChip FIFO backend holds no sensor init tables;
  format and dimensions come from the user's `FrameDesc`.
  `begin()` requires TEST1 readback, then
  `capture_start(desc)` -> `capture_done()` polling
  (or `capture_wait`) -> `read_row` (burst restarted per row,
  CS released between rows) / `read_to` (JPEG pass-through
  sink). Out-of-state operations are sticky failures;
  recovery after a held frame is `clear()` -> `flush()`.
  Generation differences (FIFO capacity, leading dummy byte,
  multi-capture/rewind/low-power) are compile-time Traits;
  bits that still need hardware confirmation are replaceable
  constants (a non-zero VSYNC polarity mask in Traits is
  actually applied to the TIM register by `begin()`; the
  default mask 0 leaves it untouched). `make_arduchip_capture(...)` connects it to
  `Camera`. For JPEG, the final chunk's real byte count is
  available via `last_chunk_bytes()` inside the sink and
  after `capture_to` returns.
- On the ESP32-P4 CSI path, sensor init is done by the
  esp_cam_sensor OV5647 driver. Do not apply the bundled
  OV5647 tables to the same sensor (SCCB contention).
  ISP-converted RGB565 / GRAY8, RAW8 statistics, YUV422_YUYV
  and JPEG pass-through are supported; RAW10 is rejected.
  The module has an internal XCLK (25MHz on the genuine v1);
  the difference from the tables' 24MHz assumption is a
  hardware-check item.
- The ESP32 DVP adapter (`CamerastreamEsp32Dvp.h`, opt-in) and
  the ESP_Video adapter reject a non-JPEG frame whose byte
  length is not divisible by its height (a layout, such as
  omitted final-row padding, where the stride cannot be
  inferred): the frame buffer is returned and `begin_frame`
  fails. Stride padding itself is absorbed. Calling
  `begin_frame` while a previous frame is held also returns
  that frame and fails (failure always means released).
- Register-table sentinels: OV5647 uses `reg == 0xeeee` for a
  `value` ms delay and `reg == 0xffff` as terminator.
  OV2640 keeps the upstream `reg == 0x00` delay sentinel with
  count-based ends. Both need the delay-function overload of
  `apply_table`; the no-delay overload fails with
  `Error::BadFormat` (entries before the sentinel have
  already been written).

## XIAO ESP32-S3 Sense pinout source

The pinout in `examples/CameraEsp32DvpBasic/` follows the
Seeed Studio official Wiki.

- Camera-slot GPIO table (XMCLK=10, DVP_Y2..Y9, PCLK=13,
  VSYNC=38, HREF=47, CAM_SCL=39, CAM_SDA=40):
  https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/
- PWDN / RESET are not among the 14 camera-slot GPIOs and are
  `-1` (unconnected) in Seeed's official sample:
  https://wiki.seeedstudio.com/tinyml_course_Image_classification_project/

OPI PSRAM must be enabled; the frame buffer lives in PSRAM
(`CAMERA_FB_IN_PSRAM`).

## Verification status (by layer, as of 0.5.2)

The host check count is measured at 0.5.2. The Flash / RAM
figures below are from 0.5.0 and were not re-measured at 0.5.2.

- Host: **3430 checks, all passing** (ROI/downsampling/
  conversion known values, threshold, histogram, mean,
  difference, frame-size and RAM checks, OV5647/OV2640 ID
  checks and write sequences for all bundled modes, sentinel
  rules, clock override, JPEG quality, ArduChip TEST1,
  state machine, length validation, row extraction and CS
  release, both dummy-byte Traits, JPEG sink chunking,
  recovery paths, capture adapter, plus pre-release audit
  regressions). `g++ -std=c++11 -Wall -Wextra -Werror`,
  `bash tests/run_host_tests.sh`
- Sanitizers: ASan+UBSan all passing
  (`CAMERASTREAM_SANITIZE=1 bash tests/run_host_tests.sh`)
- Adapter syntax: compiled and run against mock headers
- Nano real compile: `examples/CameraCoreMockNano`,
  **Flash 7,830B / RAM 742B** (arduino:avr 1.8.8,
  `arduino:avr:nano`, no warnings; includes OV5647 800x640
  and OV2640 240x240 table mock application, ArduChip mock
  SPI frame statistics and Arduino SPI transport init).
  Including the OV2640 Modes header unused costs 0 bytes.
  Tables are in PROGMEM (no RAM). A sketch instantiating
  both `ov5647_apply_mode_mipi` (1080p, incl. AE/banding)
  and `ov2640_apply_mode` also compiles for Nano
  (Flash 3,854B / RAM 201B).
- ESP32 real compile: `examples/CameraEsp32DvpBasic`,
  **Flash 359,977B / RAM 35,212B** (ESP32 core 4.0.0,
  `esp32:esp32:XIAO_ESP32S3:PSRAM=opi`, no warnings).
  `esp_camera_init()` uses the real pinout, but this proves
  API compatibility and linking only, not camera operation.
- ESP32-P4 real compile: `examples/CameraEsp32P4CsiOv5647`,
  **Flash 1,043,574B / RAM 30,360B** (ESP32 core 4.0.0,
  `esp32:esp32:esp32p4:PSRAM=enabled`, no warnings).
  Proves API compatibility with the real `ESP_Video.h` and
  linking only. The P4 prebuilt libs in core 4.0.0 have the
  OV5647 driver enabled (`CONFIG_CAMERA_OV5647`, default
  RAW8 800x800 50fps, MIPI CSI device and ISP enabled).
  The P4 example is in the public repository CI (not in the
  development repository CI; board definition fixed to the
  generic esp32p4 with PSRAM enabled).
- Hardware: **not yet tested** (all configurations)

CI runs the host tests (plain + sanitizers) and the Nano /
XIAO ESP32-S3 example compiles. The public repository CI also
compiles the P4 example (the development repository CI does
not).

## Non-goals

- JPEG decoding, H.264, face recognition or other heavy
  processing
- Bayer demosaicing or ISP-like image processing
- Bundling init tables without a source (OV5647 DVP,
  OV2640 QVGA RGB565, OV5642, ...)
- RAW10 unpacking row conversion (use ISP-converted formats
  or RAW8 for statistics)

## Hardware check procedure (not yet performed)

1. **Nano/Uno + FIFO module** (ArduCAM-Mini class):
   TEST1 via `ArduChipArduinoSpi`, sensor ID via SCCB
   (`Ov2640::begin()` for Mini-2MP), JPEG pass-through length
   and SOI/EOI after `ov2640_apply_mode`, mean brightness
   changes with light/dark at 240x240 RGB565 / QVGA YUV422,
   then settle the XCLK (20MHz) assumption, dummy-byte
   behavior and FIFO length mask. Check level shifting and
   power first.
2. **XIAO ESP32-S3 Sense / ESP32-CAM class**:
   mean brightness changes with light/dark at QVGA RGB565
   with `CameraEsp32DvpBasic`, JPEG pass-through length.
3. **ESP32-P4 + OV5647 CSI** (RPi Camera v1):
   check cable orientation, CAM_IO0 and SCCB before power,
   then the official ESP_Video `mipi_csi_camera` example
   for dequeue, then mean brightness with
   `CameraEsp32P4CsiOv5647`, then the XCLK 25/24MHz
   question (measured fps, link errors) and RGB565 byte
   order.

## Wiring

### Nano / Uno + ArduCAM-Mini class FIFO module

- SPI (mode 0, SCLK max 8MHz) + CS, SCCB (I2C) 2 wires, power.
  The module is 3.3V logic; 5V boards need level shifting.
- Sensor init is on the SCCB side (Mini-2MP: `Ov2640` +
  `ov2640_apply_mode`); capture and readout are ArduChip.
  Pick Traits for the module generation (FIFO capacity,
  leading dummy byte). The default Traits are Mini-2MP
  (dummy byte present); using them on a Plus shifts every
  row by one byte, so always match them.
- Needs hardware confirmation: dummy/re-send behavior with
  per-row burst restart, FIFO length mask, GPIO_DIR bits,
  VSYNC polarity, module internal XCLK vs the 20MHz table
  assumption.

### XIAO ESP32-S3 Sense

- Pinout as above. OPI PSRAM must be enabled. Sensor control
  belongs to esp32-camera; this layer does row processing.

### ESP32-P4 + Raspberry Pi Camera v1 (OV5647)

- Requires a P4 board with a 15-pin 1.0mm CSI FFC connector
  (e.g. ESP32-P4-Function-EV-Board, Waveshare Touch-LCD
  series / ESP32-P4-NANO; 22-pin 0.5mm boards need a
  converter cable).
- **Cable contact side matters**: the EV-Board needs a
  reverse-contact FFC cable for the RPi camera (BSP note).
  Reverse insertion swaps pin 15 (3.3V) and pin 1 (GND) and
  can short the supply; verify pin 1 position and continuity
  before powering.
- Module power is 3.3V only. Pin 11 (CAM_IO0) is an
  active-high power enable: if the board drives it from a
  GPIO, drive High and wait 20ms; if fixed at 3.3V, do
  nothing (see `CAM_IO0_PIN` in the example).
- XCLK is internal to the module (25MHz on the genuine v1);
  there is no XCLK pin on the FFC. Whether the
  esp_cam_sensor 24MHz tables work as-is (+4.2%) is a
  hardware-check item. Never inject a clock into pins 11/12.
- SCCB on the EV-Board official example is SDA=GPIO7 /
  SCL=GPIO8. Strong pull-ups to 3.3V (about 1.5-1.8k ohm)
  are recommended.
- Sensor init belongs to esp_cam_sensor; do not apply the
  bundled OV5647 tables on top (SCCB contention).
- The example uses about 1.04MB Flash (79% of the default
  partition); consider a larger partition scheme in practice.

## License

Low Copyright Custom License v2.4, same as Pinstream
(`LICENSE`, name substituted with Camerastream only).
Only `src/CamerastreamOv5647Modes.h` and
`src/CamerastreamOv2640Modes.h` are Espressif-derived and
under the Apache License 2.0 (attribution in `NOTICE`, full
text in `THIRD_PARTY_LICENSES/Apache-2.0.txt`; the OV2640
side also records the OpenMV / MIT notice of the register
definition source in `NOTICE`).

## References

- Seeed Studio Wiki: Camera Usage for Sense Version
  https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/
- Espressif FAQ: camera-capable chips, esp32-camera / esp-video
  https://docs.espressif.com/projects/esp-faq/en/latest/application-solution/camera-application.html
- esp_cam_sensor component (OV5647)
  https://components.espressif.com/components/espressif/esp_cam_sensor/versions/2.4.0/readme
