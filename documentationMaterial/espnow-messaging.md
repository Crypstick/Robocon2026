# Robot link: binary ESP-NOW messaging + BusLinker / navX2 fixes

Covers:
- `src/protocol.py` and `src/*/protocol.h`
- `src/RoboconRobotSlave_armSeqTest/` (robot)
- `src/roboconPCMaster_bin/` (ESP32 wired to the PC)
- `src/esp32_controller_armSeqTest.py` (PC)

The older JSON pair (`src/RoboconRobotSlave`, `src/roboconPCMaster`, `esp32_controller_ESPNOW.py`) is unchanged. **It needs the old master firmware**, because only one master can be flashed at a time.

Researched 25 Nov 2026 against arduino-esp32 core 3.3.12 (ESP-IDF 5.5.5) and ArduinoJson 7.4.3, as installed on Kevin's PC.

## 1. Why the change

| | JSON (before) | Binary (now) |
|---|---|---|
| PC→robot command, 4 arm servos | 213 B | 15 B CMD (+25 B ARM_TGT only until acked) |
| PC→robot command, 8 arm servos | **304 B: over the 250 B ESP-NOW limit** | worst case 93 B (CMD + ARM_TGT + ARM_CFG) |
| Robot→PC telemetry | 164 B | 56 B packet (60 B framed) |
| PC→master serial use at 50 Hz, 115200 baud | ~94 % | ~19 % |
| Parsing | ArduinoJson inside the ESP-NOW callback (Wi-Fi task) | `memcpy` + FreeRTOS queue in the callback, decode in `loop()` |

**ESP-NOW payload limits**
- v1.0 max is 250 B: `ESP_NOW_MAX_DATA_LEN` (`esp_now.h:35-36`, core 3.3.12).
- v2.0 allows 1470 B: `ESP_NOW_MAX_DATA_LEN_V2`, added in ESP-IDF 5.4 and arduino-esp32 3.3.0 ([ESP-NOW docs](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/network/esp_now.html), [3.3.0 release](https://github.com/espressif/arduino-esp32/releases/tag/3.3.0)).
- Both peers must be v2 for anything over 250 B. v1 receivers truncate or drop larger packets (`esp_now.h:147-152`).
- **Not needed here:** the binary messages stay far below 250 B.

**Callbacks:** *"The receiving callback function also runs from the Wi-Fi task. So, do not do lengthy operations in the callback function. Instead, post the necessary data to a queue and handle it from a lower priority task."* ([ESP-NOW docs](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/network/esp_now.html)). The old sketches parsed JSON and called `Serial.println` there.

**`ESP_ERR_ESPNOW_NO_MEM`:** *"out of memory, when this happens, you can delay a while before sending the next data"* (`esp_now.h:221`). Both ends now drop that packet, because the next 20 ms command or 50 ms telemetry replaces it.

## 2. Protocol

**Radio packet** (one `esp_now_send`, ≤ 250 B): `[ver u8 = 1][seq u8]`, then records `[type u8][len u8][payload]`.
- Unknown types are skipped using `len`.
- A packet with the wrong `ver` is dropped.
- All values are little-endian. The ESP32 is little-endian (`XCHAL_HAVE_BE 0`), and Python uses `'<'` struct formats, which never pad ([struct docs](https://docs.python.org/3/library/struct.html)).

**Serial frame** (PC ⇄ master only): `COBS(packet ‖ CRC16_le)`, then `0x00`.
- **COBS** (Cheshire & Baker 1999, [doi:10.1109/90.769765](https://doi.org/10.1109/90.769765)) removes every 0x00, so 0x00 can mark frame boundaries. It costs 1 byte per 254.
- **CRC** is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Python's equivalent is `binascii.crc_hqx(data, 0xFFFF)` ([binascii](https://docs.python.org/3/library/binascii.html)). Test vector: `"123456789"` → `0x29B1`.
- **The radio leg has no CRC of its own.** ESP-NOW frames end in an FCS, and the peer is CCMP-encrypted ([ESP-NOW docs](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-reference/network/esp_now.html)).
- **Resync:** the PC's `FrameReader` resyncs on the next 0x00 after boot text or a corrupted frame. Frames with a bad CRC are counted and dropped.

### Registry

| Type | Name | Direction / rate | Payload | Size |
|---|---|---|---|---|
| 0x01 | CMD | PC→robot, every tick (50 Hz) | f32 transVel, transAngle, cmdRot · u16 buttons (bit i = `BUTTON_ORDER[i]`) · u8 flags (b0 zeroYaw, b1 clearErrors) | 15 |
| 0x02 | ARM_TGT | PC→robot, every tick **until TELEM.armAckN == n** | u16 n · u8 flags (b0 STOP) · u8 useMask (bit 0 = "None" = leave that servo alone) · u8 count · count × {i16 pos, i16 speed, u8 acc} | 5 + 5c |
| 0x03 | ARM_CFG | PC→robot, every 1 s | u8 count · u8 ids[count] · i16 limMin, limMax · f32 KP, KI, KD | 17 + c |
| 0x81 | TELEM | robot→PC, 20 Hz | f32 vel[4] · u32 err[4] · u8 state[4] · f32 hdgTarget, yaw, corr · u16 armAckN · u8 rxDropped · u8 imuErr | 52 |
| 0xF0 | LOG | master→PC | UTF-8 text (boot, selftest, error counters once a second) | ≤ 200 |

**Adding a message:**
1. Pick a free type byte.
2. Add the packed struct and a `static_assert(sizeof)` to `protocol.h`. Copy the file to *both* sketch folders.
3. Add the matching `struct.Struct('<…')` to `protocol.py`.
4. Handle it in the robot's `handlePacket()`.

The master never needs changing. `py src/protocol.py --selftest` checks that the round trip, COBS edge cases and CRC all work, that the worst case is ≤ 250 B, that the two `protocol.h` copies are identical, and that the struct sizes match. The master also re-checks COBS and CRC at every boot and reports "selftest OK/FAILED" as a LOG record, because the C code can't be run on the PC.

## 3. BusLinker on GPIO12 → boot loop

**Symptom** with the BusLinker connected: `rst:0x10 (RTCWDT_RTC_RESET),boot:0x33 … invalid header: 0xffffffff`, repeating.

**Cause:**
- GPIO12 is the strapping pin MTDI. *"MTDI = 1, VDD_SDIO pin is powered from internal 1.8 V LDO"* ([ESP32 datasheet v5.3 §3.2](https://documentation.espressif.com/esp32_datasheet_en.pdf); same text in [WROOM-32E datasheet §4.2](https://documentation.espressif.com/esp32-wroom-32e_esp32-wroom-32ue_datasheet_en.pdf)).
- The latches are sampled at every reset.
- The BusLinker's TX idles high into the ESP32's RX on GPIO12, so the module's 3.3 V flash gets 1.8 V and reads back as `0xFF…`.
- `boot:0x33` instead of the normal `0x13` is that MTDI bit reading high.

**Fix:** BusLinker → ESP32 RX moves to **GPIO27**, directly above GPIO14 on DevKit V1 / DevKitC. TX stays on 14. GPIO27 is neither a strapping nor a flash pin. HiWonder's own ESP32 example uses 16/17 ([BusLinker wiki](https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/2_ESP32_Development.html)).

**Still to check on the hardware:**
- **Logic level:** the BusLinker V3.0 manual doesn't state it ([manual](https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/1_BusLinker_V3.0_Servo_Debugging_Board_User_Manual.html)). Measure TX idle with a meter. ESP32 IO absolute max is 3.6 V (datasheet Table 5-1), so if TX is ~5 V, add a divider (1 kΩ / 2 kΩ) into GPIO27.
- **Jumpers:** "Servo" + "TTL" for MCU use.
- **Power:** the board takes 5–14 V. Power servos and BusLinker from the battery, with one common ground point.

**Library change** (`C:\Users\kevin\Arduino\libraries\HX_30M`, not in this repo):
- `SerialServo`'s constructor used to call `Serial1.begin()`. As a global object it can run before `Serial1` itself is constructed, and `HardwareSerial::begin()` then aborts with "MUTEX Lock failed" (`HardwareSerial.cpp:330-335`, core 3.3.12).
- The constructor now only stores settings, and `servo.begin()` starts the UART. The robot sketch calls it in `setup()`.
- Other sketches that never call `begin()` still work, because the first servo command calls it (`tx_frame_write`).

## 4. navX2 "no ACK from IMU"

**Wire return codes in this core** (I2C-NG driver, `Wire.cpp:468-475`):
- 0: ok
- 2: address NACK (zero-length probe only)
- **4: data NACK or other.** A NACK during a write surfaces as `ESP_ERR_INVALID_STATE`, which maps to 4.
- **5: timeout.** The bus is busy or stuck, which *"usually"* means missing pull-ups (`i2c_master.h:167, 236-243`).

The robot now reports which code it got. It shows in telemetry `imuErr` (rerun `robot/imu/i2c_err`, plus a log line when it changes), and in a once-a-second serial line with counts per code.

**Pull-ups:** the core only enables the internal ~45 kΩ pull-ups (`esp32-hal-i2c-ng.c:131`). The IDF warns these are *"not strong enough … Recommend proper external pull-up"* (`i2c_master.h:35`). **Add 4.7 kΩ from SDA (22) and SCL (23) to 3.3 V.**

**Wiring:** *"The bus lines are most susceptible to crosstalk and interference at the HIGH level because of the relatively high impedance of the pull-up devices"* ([NXP UM10204](https://www.nxp.com/docs/en/user-guide/UM10204.pdf) §7.5). Keep SDA/SCL away from the 1 Mbaud servo UART and servo power, and twist each with GND.

**Recovery:** after 5 failures in a row, the robot runs `Wire.end()`, then sends up to 9 SCL pulses while SDA is low, then a STOP, then `Wire.begin(22,23,100000)` (UM10204 §3.1.16). `Wire.setTimeOut(10)` (default 50 ms, `Wire.cpp:44`) stops a stuck bus from stalling the 20 ms loop.

**If it stays flaky:** the navX2 also supports SPI (2 Mb/s, Kauai Labs' preferred interface) and TTL UART ([navX2 datasheet](https://s3.amazonaws.com/docusync-files/7c4b29b224c49d29578d706be92e607dfd9b472578b0e3c606763251b0940533/am-3060c%20navX2_MXP_Datasheet_V2.pdf), [selecting an interface](https://pdocs.kauailabs.com/navx-mxp/guidance/selecting-an-interface/)).

## 5. Bring-up checklist

1. Rewire RX 12 → 27, measure the TX level, add the I2C pull-ups.
2. Flash `RoboconRobotSlave_armSeqTest`. It should boot with `boot:0x13` and no "invalid header" while the BusLinker is connected.
3. Flash `roboconPCMaster_bin`. The PC script should print `[master] master boot … selftest OK` and `[master] Ready`.
4. Run `py src/protocol.py --selftest`, then the controller script:
   - Telemetry appears in rerun.
   - A shoulder press moves the arm, and the resends stop once the robot acks.
   - D-pad down is the e-stop.
   - `robot/imu/i2c_err` stays at 0.
