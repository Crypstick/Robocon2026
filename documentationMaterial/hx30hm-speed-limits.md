# HX-30HM / HX-10HM speed limits: can they be "overclocked"?

Covers:
- `C:\Users\kevin\Arduino\libraries\HX_30M\` (`HX_30HM.cpp`, `HX_30HM_Def.h`)
- `src/esp32_controller_armSeqTest.py` (arm poses, `arm_clamp_speed`)
- `src/RoboconRobotSlave_armSeqTest/` (calls `sync_write_pos_ex`)

Researched 25 Nov 2026. Nothing was written to a servo; no code was changed. **Inference** marks anything not stated in a source.

## 1. Summary verdict

- **HX-30HM: no worthwhile register "overclock".** Hiwonder's own register list gives the HX-30HM no-load speed as **49.776 RPM = 3400 steps/s at 11.1 V** ([xls](#sources), sheet 基本参数, rows 1-2 and 7). So the library's ±3400 clamp is the motor's measured no-load speed, not an arbitrary firmware cap. The product page claims 0.19 s/60° ≈ 3590 steps/s, about 6 % more (search snippet, see §2).
- **The only real lever is supply voltage.** Speed of these DC-motor servos scales with voltage. Feetech's STS3215 sheet shows 42 RPM at 6 V and 52 RPM at 7.4 V, both ≈ 7.0 RPM/V ([STS3215 spec](#sources)). Running at **12.6 V** (top of Hiwonder's 9-12.6 V range) should give about **+13 %, ≈ 3850 steps/s no-load** (**inference**, linear scaling). Above 12.6 V is out of spec.
- **To use that headroom you must get past the library clamp.** Either send speed **0** in position mode (0 = no limit / max speed per Hiwonder's SDK docs), or use PWM mode 2 at ±1000. Both run the motor at full duty. Under load the gain shrinks.
- **HX-10HM is different.** It is rated **0.10 s/60° at 11.1 V = 100 RPM ≈ 6830 steps/s** (local HX-10HM manual §1.2). The ±3400 clamp, copied from the HX-30HM, therefore **halves** its speed on paper. However, Hiwonder's own manual for the same servo still lists ServoStudio Speed as 0-3400, so the firmware may clamp too. That needs a bench test.
- **Biggest practical win, no hardware risk:** `TO_UNCAPPER` asks for `[1905, 6945, 3915]` (`esp32_controller_armSeqTest.py:98`). Clamping each value on its own to 3400 turns the intended 127:493:261 ratio into 1905:3400:3400, so the joints no longer arrive together. Scale the whole row by 3400/6945 instead: `[933, 3400, 1917]`.

## 2. Units and rated speed

| Quantity | Value | Source |
|---|---|---|
| Speed register unit | steps/s; 50 steps/s = 0.732 RPM | Hiwonder xls row 36 (reg 46: 0-3400 步/s); same in Feetech STS3215 spec p.2 |
| 1 step | 360/4096 = 0.0879° | Hiwonder xls 基本参数 row 5 |
| 3400 steps/s | 298.8 °/s = **49.8 RPM** = 0.201 s/60° | calculation |
| HX-30HM no-load | **49.776 RPM / 3400 steps/s at 11.1 V, 150 mA** | Hiwonder xls 基本参数 rows 1, 2, 7, 8 |
| HX-30HM product page | 0.19 s/60° (≈ 52.6 RPM ≈ 3590 steps/s), 30 kg·cm, 9-12.6 V, both at 11.1 V | [hiwonder.com/products/hx-30hm](https://www.hiwonder.com/products/hx-30hm). Seen via search snippet only: the page returned HTTP 429 |
| HX-10HM | **0.10 s/60° = 100 RPM ≈ 6830 steps/s**, 10 kg·cm, rated 11.1 V, range 9-12.6 V, stall 3 A | `Downloads\1. HX-10HM Bus Servo User Manual.pdf` §1.2 |
| HX-10HM GUI speed range | "Speed -- speed, range 0~3400, unit steps/s" | same manual §1.4.3.3 |
| Voltage warning | "operating voltage is 9~12.6 V … Excessive voltage can damage the servo" | same manual §1.3 item 1 |
| Acceleration unit | 100 steps/s² per count (reg 41, 0-254) | xls row 33; HX-10HM manual §1.4.3.3 |
| PWM (reg 44) | -1000..1000, 0.1 % duty, sign bit 10 | xls row 35 |

The 6945 in `TO_UNCAPPER` equals 101.7 RPM. That is plausible only for an HX-10HM, and 2× the HX-30HM's no-load speed.

## 3. Register comparison (EEPROM 0-39 plus speed-related RAM)

"Hiwonder xls" is the official `HX-30HM寄存器列表及参数.xls` (V3.7, firmware 2.43) from Hiwonder's GitHub SDK. Its row 0 names the firmware image **`SMServo2.40-STM32-485(190225).bin`**. "SM" matches Feetech's SM/SMS line, which supports the Feetech-derived theory (**inference**). Feetech columns come from Waveshare's ST map, a Feetech rebrand (secondary), checked against Feetech's FTServo_Arduino defines.

| Addr | Feetech STS name (default) | HX-30HM documented? | Evidence / note |
|---|---|---|---|
| 9-12 | Min / max angle limit (0 / 4095) | **No**, but exists | Bench-proven earlier (project memory). Matches the Feetech `SMS_STS_MIN/MAX_ANGLE_LIMIT` defines |
| 13 | Max temperature (70 °C) | Yes, 70 °C, 0-120 | xls row 11 |
| 14 | Max input voltage | Yes, default 80 (0.1 V) | xls row 12. 8.0 V looks like a 7.4 V Feetech leftover, but voltage protection is off by default (see 19) |
| 15 | Min input voltage (4.0 V) | Yes, 40 | xls row 13 |
| 16-17 | Max torque (1000, copied to 48 at power-on) | Yes, 1000 = 100 % stall | xls row 14. **Already at maximum, so no speed headroom** |
| 18 | Phase (bit2 speed unit, bit3 "0 = stop/max", bit6 PWM freq) | **No** | Waveshare ST map §2.4: "do not change unless required". **Do not write** |
| 19 | Unload / protection condition | Yes, default 44 | xls row 15: 44 = bits 2, 3, 5 = temperature, current, overload. **Voltage and sensor protection are off** |
| 20 | LED alarm condition | Yes, default 47 | xls row 16 |
| 21-23 | Position P / D / I | Yes, 32 / 32 / 0 | xls rows 17-19. Changes stiffness, not top speed |
| 24-25 | Min startup force (24); Feetech integral limit (25) | 24-25 = min startup force (2 B, 16 ‰) | xls row 20. Feetech's integral limit at 25 is not present |
| 26-27 | CW / CCW dead zone (1) | Yes, 1 / 1 | xls rows 21-22; `HX_30HM_Def.h:8-9` |
| 28-29 | Protection current (Feetech: 6.5 mA units, ≤ 3250 mA) | Yes, **1 mA units, default 6000** (range column says 511) | xls row 23. The range column contradicts the default |
| 30 | Angle resolution (1) | **No** | Waveshare ST map. **Do not write** |
| 31-32 | Position offset | Yes, ±2047, sign bit 11 | xls row 24; `HX_30HM_Def.h:10-11` |
| 33 | Mode (Feetech adds 3 = step) | Yes, 0-2 | xls row 25; `HX_30HM_Def.h:12` |
| 34 | Protective torque (20 %) | Yes, 20 | xls row 26 |
| 35 | Protection time (200 × 10 ms) | Yes, 200 | xls row 27 |
| 36 | Overload torque (80 %) | Yes, 80 | xls row 28 |
| 37 | Speed-loop P (mode 1) | Yes, 10, range 0-100 | xls row 29. Affects tracking, not the ceiling |
| 38 | Overcurrent time (200 × 10 ms) | Yes, 200 | xls row 30 |
| 39 | Speed-loop I (mode 1) | Yes, 10 | xls row 31 |
| 44-45 | PWM open-loop / goal time | Yes, ±1000 | xls row 35 |
| 46-47 | Goal speed (Feetech: up to 32767, default "factory max") | Yes, **0-3400** steps/s | xls row 36 |
| 48-49 | Torque limit (RAM) | Lib only (`HX_30HM_Def.h:23-24`) | Not in xls. Feetech: copied from 16 at power-on |

The xls matches Feetech's address layout exactly from 13 to 39. **Caution:** Hiwonder's English `docs/register_table_en.md` in the same repo shifts several addresses by 1-3 (for example "max torque 0x13", "over-current 0x1F", "dead zone 0x1B/0x1C"). That conflicts with both the xls and `HX_30HM_Def.h`, so treat the md file as a bad transcription and the xls as authoritative.

**No max-speed register exists** in either family. Feetech's speed ceiling is a factory default in reg 46 plus the motor itself; nothing in EEPROM 0-39 raises it.

## 4. What actually caps speed

1. **Library clamp (software, ours):** `LIMIT(speed, -3400, 3400)` at `HX_30HM.cpp:438, 452, 493, 536`; PWM `±1000` at `:470`. Feetech's official SDK has **no** speed clamp; it only sets bit 15 for the sign (FTServo_Arduino `SMS_STS.cpp`, `WritePosEx`/`WriteSpe`). Hiwonder's own SDK (`esp32/HiwonderServo.cpp:173-177`, `python/hiwonder/servo.py:237-249`) does not clamp either, and documents "If both are 0 the servo moves at maximum speed."
2. **Firmware value range:** the xls documents reg 46 as 0-3400. Whether the firmware rejects or clamps larger values is **unknown**. The firmware is encrypted: `Downloads\HX-10HM_V3.11_20251204.sfw` has 7.996 bits/byte entropy and no readable strings, so patching it is not an option.
3. **Physics (the real cap):** at full PWM the speed is set by supply voltage minus back-EMF. Feetech's 42 RPM at 6 V vs 52 RPM at 7.4 V is ∝ V (STS3215 spec §5-2). The HX-30HM's own no-load figure is exactly 3400 steps/s at 11.1 V. **Inference:** commanding more than about 3400-3600 steps/s at 11.1 V cannot be tracked. The speed loop saturates at 100 % duty, and the only effect is lost synchronisation and a larger following error.
4. **Load:** the speed figures are no-load. Hiwonder recommends a working load of 1/5 to 1/3 of stall (HX-10HM manual §1.3 item 6). Arm joints under gravity will run slower than no-load.

## 5. Options ranked

| # | Option | Expected gain | Risk |
|---|---|---|---|
| 0 | **Scale pose speed rows proportionally** instead of clamping each value | No raw speed gain, but joints arrive together again; `TO_UNCAPPER` becomes `[933, 3400, 1917]` | None |
| 1 | Run the bus at **12.6 V** (fresh 3S or a 12.6 V supply) | ≈ +13 % no-load, ≈ 3850 steps/s (**inference**) | Low. Inside rating. Check the PSU and BEC, and the other loads on that rail |
| 2 | **Speed = 0 in position mode** (max effort, use acc 41 to soften) | Up to the true motor limit, perhaps 3400-3600 at 11.1 V | Low to medium. Fastest moves, harsher stops and more gear shock. "0 = max" is documented by Hiwonder's SDK, not yet bench-checked |
| 3 | **PWM mode 2, ±1000** with ESP32 position loop | Same ceiling as #2, no speed loop | Medium. No servo-side position hold, and mode is an EEPROM register (33) |
| 4 | Raise library clamp for **HX-10HM IDs only** (e.g. 6800) | Up to 2× **if** the firmware accepts it | Low to medium. A per-model test is needed; the manual's GUI limit says 3400 |
| 5 | Tune speed-loop P/I (37/39), position P (21) | Faster settling, not a higher top speed | Medium. EEPROM writes, possible oscillation |
| 6 | Supply above 12.6 V | Proportional, in theory | **High.** "Excessive voltage can damage the servo" (HX-10HM manual §1.3) |
| 7 | Phase (18), resolution (30), firmware patch | None proven | **High.** Undocumented, encrypted firmware, bricking risk |

## 6. Safe test procedure (not executed)

Use one servo off the arm, horn free, on a current-limited bench supply. Keep `lock 55 = 1` throughout, so no EEPROM write survives a power cycle.

1. **Read only.** Dump regs 0-70 per servo and log them. Record firmware 0-1 and model 3-4 to tell the HX-30HM and HX-10HM apart. Compare with the xls defaults (13 = 70, 16 = 1000, 19 = 44, 21 = 32, 37 = 10 …) and with Feetech's defaults. Note 18 and 30 but **do not write them**.
2. **Baseline at 11.1 V:** mode 0, acc 0. Command a 4000-step move at 3400 and log present speed (58-59), current (69-70), temperature (63) and voltage (62) at ≥ 50 Hz.
3. **Speed 0** (max effort) with the same move. If the peak at 58-59 is ≤ 3400, physics is the cap at this voltage.
4. **Raw write above the clamp:** bypass the clamp with a one-off raw `general_write` to 46-47, trying 3600, then 4000. Read 46-47 back. If it reads back as 3400 or its old value, the firmware clamps. Compare the peak speed.
5. **Mode 1** (wheel mode, RAM only with lock = 1), speeds 3400 → 3800 → 4200 in steps. Stop if present speed stops rising (saturation) or current is above ~2 A sustained.
6. **Repeat 2-5 at 12.6 V.** The expected result is roughly a 13 % higher ceiling.
7. **HX-10HM IDs:** repeat 4-5 with 5000 and 6800.
8. **Abort conditions:** temperature 63 above 60 °C, status 65 not 0, a stall, or an odd noise. Afterwards, power-cycle and re-read regs 0-40 to confirm nothing persisted.

**Risks:** voiding Hiwonder support if you go out of spec; heat at sustained high duty (70 °C cutoff, xls row 11); overcurrent trips (6000 mA, 2 s); gear wear and shock from acc 0 at full speed; and EEPROM wear and bricking if lock 55 = 0 is left on, or regs 6 (baud), 5 (ID), 18 or 30 are written by mistake.

## 7. Open questions

- Which arm IDs (7, 10, 6, 11) are HX-10HM and which are HX-30HM? Step 1's model read answers this.
- Does the firmware accept reg 46 > 3400, and does "0 = max" apply here? Phase bit 3 is undocumented by Hiwonder.
- What is the real HX-30HM no-load speed: 3400 (xls) or about 3590 (0.19 s/60° product page)?
- Over-voltage default 80 (8.0 V) on an 11.1 V servo: is it really live? It is moot only while bit 0 of reg 19 stays 0.
- Side finding (not speed-related): `write_pos_ex` and `write_reg_pos_ex` put `_pos` into the speed bytes (`HX_30HM.cpp:461, 503`), so the commanded speed equals the target position. The robot uses `sync_write_pos_ex`, which is correct (`RoboconRobotSlave_armSeqTest.ino:799, 825`).

## Sources

- Hiwonder HX-30HM register list V3.7 (xls) and SDK: [github.com/Hiwonder/hiwonder-servo-sdk](https://github.com/Hiwonder/hiwonder-servo-sdk): `HX-30HM寄存器列表及参数.xls`, `docs/register_table_en.md`, `esp32/HiwonderServo.cpp`, `python/hiwonder/servo.py`
- HX-10HM user manual (Hiwonder): `C:\Users\kevin\Downloads\1. HX-10HM Bus Servo User Manual.pdf`
- HX-30HM product page: [hiwonder.com/products/hx-30hm](https://www.hiwonder.com/products/hx-30hm) (snippet only, rate-limited)
- Feetech STS3215 product specification, 2020-04-10: [mantech.co.za PDF](https://www.mantech.co.za/datasheets/products/sts3215-200620a-1.pdf), [translated copy](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf)
- Feetech official Arduino SDK: [ftservo/FTServo_Arduino SMS_STS.h / .cpp](https://github.com/ftservo/FTServo_Arduino)
- Feetech ST memory map (Waveshare rebrand): [docs.waveshare.com ST map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)
- Local: `HX_30HM.cpp`, `HX_30HM_Def.h`, `esp32_controller_armSeqTest.py:98, 150-170`, `Downloads\HX-10HM_V3.11_20251204.sfw` (encrypted)
