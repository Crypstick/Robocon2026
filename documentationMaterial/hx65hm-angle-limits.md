# HX-65HM angle limits: why the saved write of -30719..30719 was refused

Covers:
- `src/arm_control.py` (`ARM_LIMITS`, `SERVO_LIMITS = {15: (0, 3000)}`, `widen_limits`, `limit_bytes`)
- `src/servo_json_bridge/servo_json_bridge.cpp` (`handleSetLimits`, `writeReg`)
- `lib/HX_30HM/` (`HX_30HM_Def.h`, `HX_30HM.cpp` `general_write`)
- `src/limits_backup.json` (servo 15 = `[0, 0, 184, 11]` = 0..3000; every other servo = `[0, 0, 255, 15]` = 0..4095)

Researched 3 Dec 2026. Nothing was written to a servo and no code was changed. **Inference** marks anything a source does not state.

## 1. Summary verdict

- **Hiwonder does publish an HX-65HM user manual, but no HX-65HM register table.** The manual is in Hiwonder's official Google Drive, linked from the NexArm docs ([§6](#6-sources), S1-S3). It gives the position range and the angle-limit range only as ServoStudio GUI ranges. It does not list register addresses, the lock register, or factory default limits.
- **The manual says the HX-65HM should accept your write.** Quote: *"The Minimum/Maximum Angle Limit function restricts the servo's rotation range within a threshold of -30719 to 30719 … a position value of 0 to 4095 corresponds to a 0° to 360° rotation … approximately ±7.5 revolutions"* (S3 §1.4.3.2). That is the same range the HX-30HM accepted. So a documented firmware range limit does **not** explain the refusal.
- **Position range is 0-4095 per turn (12-bit), not 0-1500.** The manual's parameter table says *"Control angle range 0~4095 corresponding to 0°~360°"* (S3 §1.2). The 0-1500 figure comes only from the product page and resellers (S6, S7). **Inference:** it was copied from Hiwonder's older 0x55-protocol servos.
- **The baud rate is 1 Mbaud, despite the 115200 claim.** The HX-65HM manual contradicts itself: §1.1.1 and the §1.2 table say 115200, but §1.4.3.2 says *"keep the default baud rate of 1000000"*. Hiwonder's NexArm docs say the HX-65HM runs *"at a baud rate of 1,000,000 bps"*, and their example code calls `servo.begin(Serial1, 1000000, 16, 17)` (S4, S5). Your bench agrees.
- **No known register table has 0..3000 as its factory angle limits.** Feetech STS/ST: 0..4095. Feetech SCS: 20..1003. Dynamixel MX (Protocol 1.0): 0..4095. Hiwonder HX-30HM (bench): 0..4095 ([§3](#3-register-tables-compared)). Your servo also answers as **ID 15**, but the manual says the factory ID is 1 (S3 §1.2, §1.3 item 2). So someone has already reconfigured it. **Inference:** whoever set ID 15 (or a NexArm/kit factory script) probably also set max = 3000, and it is not a model default.
- **Most likely causes, in order (all inference):**
  1. **(a) One of the three writes failed.** The bridge ignores the status `general_write` returns, so this goes unseen.
  2. **(b) The HX-65HM firmware rejects this particular value.** Candidates: negative min, or max > 4095. The manual says it should not.
  3. **(c) The lock or NVS path behaves differently on this firmware.**
  4. **(d) Limits only reload at power-up.**

  [§5](#5-bench-tests-in-order) gives cheap, non-destructive tests that tell these apart.

## 2. What Hiwonder publishes for the HX-65HM

| Item | Value | Source | Status |
|---|---|---|---|
| User manual | "1. HX-65HM Bus Servo User Manual.pdf" | S1 → S2 → S3 | **Confirmed**, official Hiwonder Drive |
| Register / memory table for HX-65HM | **None found.** The HX-65HM folder has only the manual, the protocol PDF and drawings. Only the HX-30HM folder has a register list (xlsx) | S2 (folder listings) | **Confirmed absent** from that folder |
| Protocol PDF in the HX-65HM folder | "Hiwonder Magnetic Encoder Bus Servo Communication Protocol Document.pdf". It is **byte-identical** (same MD5, `2a7aeb13…`) to the copy in the HX-30HM folder. It says *"This communication protocol applies to the HX-30HM"*, 1 Mbps, and refers to an "HX-35HM memory table" (sic) | S8 | **Confirmed** |
| Position range | 0-4095 = 0-360°; centre 2047; slider 0-4095 | S3 §1.2, §1.4.3.1, §1.4.3.3 | **Confirmed** (manual) |
| Angle-limit range | -30719 to 30719 (≈ ±7.5 turns) | S3 §1.4.3.2 | **Confirmed** (manual, GUI range) |
| Angle-limit register addresses | Not stated anywhere for the HX-65HM | S3, S8 | Unknown. Regs 9-12 are an **inference** from the HX-30HM bench and Feetech |
| Target position range | -30719 to 30719 steps | S3 §1.4.3.3 | **Confirmed** |
| Multi-turn | Implied by the ±7.5-turn limit range. NexArm docs say *"Continuous 360-degree rotation capability is supported"* | S3, S4 | **Confirmed**, no detail. The HX-30HM xlsx adds *"Turn count is not retained after power-off"* (S9 sheet 2); not stated for the HX-65HM |
| Operating modes | Position, Velocity (closed loop), PWM (open loop) | S3 §1.1.1, §1.4.3.2 | **Confirmed**. Matches reg 33 = 0/1/2 on the HX-30HM (S9) |
| Position calibration (offset) | -2047..2047 | S3 §1.4.3.2 | **Confirmed** |
| Speed / acc | 0-3400 steps/s; 0-254 × 100 steps/s² | S3 §1.4.3.3 | **Confirmed** |
| EEPROM lock register | Not named in the HX-65HM manual. The protocol PDF only says *"the memory table NVS has a protection lock switch. Before modifying the ID, it needs to be turned off (set to 0)"* | S8 §1.3.3 | Address unconfirmed for HX-65HM. HX-30HM xlsx: **reg 55 (0x37) "Lock flag"**, default 0, *"Write 0 … retained after power-off. Write 1 … not retained"* (S9) |
| Default baud | **Conflicting.** Manual §1.1.1 and the §1.2 table say 115200. Manual §1.4.3.2 says ServoStudio default is 1000000. NexArm docs say 1,000,000 bps | S3, S4 | Bench: answers at 1 Mbaud. **Inference:** 1 Mbaud is the real factory default and 115200 is a copy error |
| Default ID | 1 | S3 §1.2, §1.3 | **Confirmed**. Your servo is ID 15, so it has been reconfigured |
| Product page / reseller | "0 to 1500, corresponding to 0 to 360 degrees", "default communication baud rate is 115200", 0.3° accuracy, 12-bit magnetic sensor | S6 (Hiwonder page, search snippet only: the page returned a bot check), S7 (OpenELAB) | Contradicted by the manual (0-4095) and the bench (1 Mbaud) |
| Who uses it at 1 Mbaud | NexArm (1× HX-65HM for the base) drives it with the same `HX_30HM` library as the HX-30HMs, at 1 Mbaud, positions 0-4096 | S4, S5, S10 | **Confirmed** |

Third-party (secondary, not Hiwonder): a ROS 2 project drives an HX-65HM (ID 2) on the same FF FF bus as HX-30HMs, at 115200. It uses 651.8986 ticks/rad (= 4096 / 2π) and a software `max_ticks` of 3500 for that joint (S11). This is consistent with 4096 steps/turn. The 3500 is only a driver-side clamp, so it does not show what that servo's register limit was.

## 3. Register tables compared

| Family | Addr of min / max limit | Factory min / max | Valid range | Multi-turn / special cases | Lock register | Source |
|---|---|---|---|---|---|---|
| **Hiwonder HX-30HM** (bench) | 9-10 / 11-12 (not in the register list) | 0 / 4095 | Accepts -30719..30719 (sign bit 15) | Wide limits = multi-turn. 0/0 freezes the servo | 55 (0x37), 0 = save | project memory; S9 |
| **Hiwonder HX-65HM** (bench, ID 15) | 9-10 / 11-12 (assumed) | **0 / 3000** read, factory value unknown | Manual: -30719..30719 | Manual: ±7.5 turns | Not documented | this bench; S3 |
| **Feetech STS / ST** (e.g. STS3215) | 9 / 11 | 0 / 4095 | min **0-4094**, max **1-4095** | *"In multi-turn absolute position control, this value is 0"*. Mode reg 33 = 3 is step mode | 55 (0x37), **default 1** | S12, S13 (Waveshare rebrand; AIFitLab is third-party) |
| **Feetech SCS / SC** | 9 / 11 | **20 / 1003** | min 0-1023, max 1-1023; *"the value is less than the maximum"* | *"min = max = 0 enters motor mode"* | **48** (0x30) | S14 |
| **Feetech SMSMB** (Modbus) | max at 0x0E | max 4095 | 0-4095 | n/a | n/a | S15 (third-party search result) |
| **Dynamixel MX-28** (Protocol 1.0) | 6 / 8 (CW / CCW) | 0 / 4095 | 0-4095 | 0/0 = wheel mode; **4095/4095 = multi-turn mode** | 47; *"If Lock is set to 1, the power must be turned off and then turned on again to change into 0"* | S16 |
| **Hiwonder LX / HTD (0x55 0x55 protocol)** | Command 20 (not a register) | n/a | 0-1000 = 0-240°, min < max | n/a | Saved automatically | S17 (Hiwonder PDF, hosted by Purdue) |

What the table shows (some of it inference):
- **None of these families has 0..3000 as its factory angle limits** (confirmed for the tables listed; a search for a Feetech table with max limit 3000 found only user-chosen values, S15).
- **If the HX-65HM firmware enforced Feetech STS ranges, it would reject both halves of your write.** STS allows min 0-4094 and max 1-4095, so -30719 and 30719 are both out of range. **Inference:** Feetech's pages give the ranges but do not say whether out-of-range writes are dropped or clamped. Your read-back showed the old values unchanged (not clamped to 0/4095), which fits a "drop the whole write" check.
- **No family needs a special mode before it accepts wide limits.** In Feetech STS, multi-turn is selected *by* the limits (0/0) and step mode is reg 33 = 3. Dynamixel MX selects multi-turn with 4095/4095. The HX-30HM already showed that 0/0 freezes the servo instead of enabling multi-turn (project memory). The HX-30HM xlsx allows reg 33 = 0-2 only (S9).
- **Feetech's lock flag defaults to 1, and Hiwonder's HX-30HM list says the default is 0** (S12, S9). **Inference:** if the HX-65HM firmware were closer to Dynamixel (lock = 1 cannot be cleared without a power cycle), the bridge's habit of writing 0x37 = 1 after every saved write would block later saved writes until a power cycle. On the HX-30HM, unlock-write-relock works repeatedly (bench), so this is a hypothesis for the HX-65HM only.
- **The HX-30HM xlsx has an "Angle" bit (bit 4) in reg 19 (protection enable), reg 20 (LED alarm) and reg 65 (servo status)** (S9). Feetech's ST map marks bit 4 of reg 65 as unused (S12). So Hiwonder's firmware has its own angle-error flag, and reading reg 65 after the write is a cheap check.

## 4. Possible explanations for the refused write

| # | Explanation | For | Against |
|---|---|---|---|
| a | **One of the three writes was not accepted** (unlock, data, or relock), for example a reply timeout or an error byte. Nobody saw it because `handleSetLimits` discards the `ServoStatus_t` that `general_write` returns (`servo_json_bridge.cpp:392-395`, `HX_30HM.cpp:243-267`) | Silent failure matches what you saw. Cheapest to rule out | The same code works on the HX-30HMs on the same bus |
| b | **Firmware range check** on HX-65HM is tighter than the manual says, e.g. Feetech-style 0-4095, rejects negative min, or requires max ≤ some value | Feetech STS ranges would reject both values (S12). The read-back was unchanged, not clamped | The manual explicitly gives -30719..30719 for the HX-65HM (S3 §1.4.3.2) |
| c | **Lock / NVS behaviour differs.** Lock at another address, lock = 1 latching until power cycle, or NVS writes refused while torque is on | Dynamixel P1 latches its lock (S16). The protocol PDF is generic and copied from the HX-30HM (S8) | 0x37 works on the HX-30HM. The manual says nothing about torque. Unknown on the HX-65HM until tested |
| d | **Limits saved to flash but only loaded at power-up**, so the RAM copy you read back still shows the old values | Some servos copy NVS to RAM only at boot | On the HX-30HM a saved write applied at once (project memory) |
| e | **Different firmware generation / model** (regs 0-4 differ from the HX-30HM) | Product page and manual disagree on several specs. The kit is newer (2025 drive folder) | It answers the same FF FF protocol, and NexArm drives it with the HX-30HM library (S5) |

## 5. Bench tests, in order

All tests are reads or small saved writes that you can undo. Keep `limits_backup.json`, since it already holds servo 15's original `00 00 B8 0B`. Test servo 15 alone on the bus, with an HX-30HM (e.g. servo 1) available as the control.

1. **Dump both servos (read only).** Read regs 0-70 from servo 15 and from one HX-30HM, then diff them.
   - Regs 0-1 / 3-4: firmware and servo versions. On the HX-30HM xlsx these are 3, 7 / 9, 3 (S9).
   - Reg 6: baud. Expect 0 = 1 Mbaud.
   - Reg 18 (phase) and reg 30 (angle resolution, Feetech). **Do not write these two.**
   - Reg 33: mode. Expect 0.
   - Reg 40: torque.
   - Reg 55: lock.
   - Reg 65: status, including bit 4 = Angle.

   This tells you whether (e) applies, and gives the lock's current state.
2. **Log the status of every write.** In a one-off test build of the bridge, print the `ServoStatus_t` (`error_byte` and ack or timeout) returned by each of the three `general_write` calls in `handleSetLimits`. Then read reg 55 straight after the unlock write: it should read 0, and if it does not, the problem is the lock (c). If the data write returns a non-zero error byte or no ack, that is (a) or (b).
3. **Find the accepted range with saved writes, read back after each.** Give each step one variable:
   1. **Shrink only:** max = 2999 (`00 00 B7 0B`). If even this is refused, the problem is the write path (a, c, d), not the range.
   2. Max = 4095 (`00 00 FF 0F`), the HX-30HM factory value.
   3. Max = 4096, then max = 30719 (`00 00 FF 77`), with min still 0.
   4. Min = -1 (`01 80 B8 0B`), then min = -30719.

   The first step that fails shows the firmware bound (b). If 0..4095 works but 30719 or a negative min does not, the firmware uses Feetech STS bounds, despite the manual.
4. **Write min and max separately** (2-byte write at 9, then 2-byte write at 11) instead of one 4-byte write. **Inference:** some firmwares check min < max on each half as it lands, or handle multi-register NVS writes differently.
5. **Torque off first** (reg 40 = 0), repeat the failing step, then torque back on. This tests the "NVS refused while driving" variant of (c). The bridge already does this for mode changes (`servo_json_bridge.cpp:420`).
6. **Power-cycle and read again** after a refused step. If the new values now appear, it is (d).
7. **Lock-latch check.** Power-cycle, then do *only* unlock → write → read, without relocking. If this works but the normal sequence fails after an earlier relock, the lock latches (c). Relock afterwards.
8. **Vendor tool cross-check (if a Hiwonder debugging board is available).** ServoStudio 0.1.3 (S2, "Servo Debugging Board Software") has Config → Motion Control → Min/Max Angle Limit fields with the documented ±30719 range (S3 §1.4.3.2). If ServoStudio sets -30719..30719 and the bridge cannot, compare the bytes the two send. If ServoStudio is also refused, the firmware limit is real.
9. **Check the position scale (read only).** With torque off, turn the horn slowly by hand through one full turn and read reg 56. The manual's 0-4095 predicts a wrap at 4095 → 0. A wrap at about 1500 would confirm the product page instead. The manual warns not to force the horn while it is powered with torque on (S3 §1.3 item 4).
10. **Last resort only: RESET (instruction 0x06).** It restores factory defaults (S8 §1.3.8) and would show the real factory limits. It will almost certainly also reset ID 15 → 1 and the offset, so re-ID the servo afterwards.

If steps 3.1-3.2 work but wider values do not, keep servo 15 in `SERVO_LIMITS` with the widest accepted range. That is single-turn 0..4095 if the firmware uses Feetech bounds, so multi-turn would then need a different approach on that joint.

## 6. Sources

- **S1** Hiwonder NexArm ESP32 docs, Appendix (Drive links): [wiki.hiwonder.com/projects/NexArm/en/esp32-version/docs/Appendix.html](https://wiki.hiwonder.com/projects/NexArm/en/esp32-version/docs/Appendix.html) → "3. Technical Parameter & Diagram" → "2. Servo Parameter & Manual" → `02 Servo Tutorials.txt` ([file](https://drive.google.com/file/d/1oQl3ZYbjaH0sJ6boA4F9HUcDy_d6XFfF/view)), which links "03 HX-65HM Magnetic Encoder Intelligent Serial Bus Servo"
- **S2** Hiwonder HX-65HM Drive folder: [drive.google.com/drive/folders/1FsqjvvwNQ4hp-iXx6-551cO-t9JcjNcG](https://drive.google.com/drive/folders/1FsqjvvwNQ4hp-iXx6-551cO-t9JcjNcG). Subfolders: 1. Tutorials, 2. Softwares (ServoStudio_0.1.3.exe), 3. Servo Manual & Diagram
- **S3** "1. HX-65HM Bus Servo User Manual.pdf" (Hiwonder): [drive.google.com/file/d/1JxbbrdNBN0gLBNzRKJ5nQ6iiiZraWn3B](https://drive.google.com/file/d/1JxbbrdNBN0gLBNzRKJ5nQ6iiiZraWn3B/view). Sections §1.1.1, §1.2, §1.3, §1.4.3.1-§1.4.3.3
- **S4** Hiwonder NexArm docs, 2. ESP32 Development Basics (§2.2.3 HX-65HM description, 1,000,000 bps; example `SERVO_BAUD = 1000000`): [wiki.hiwonder.com/…/2_ESP32_Development_Basics.html](https://wiki.hiwonder.com/projects/NexArm/en/esp32-version/docs/2_ESP32_Development_Basics.html). NexArm ROS manual (1× HX-65HM for the base): [wiki.hiwonder.com/…/ros-version/docs/1. NexArm User Manual.html](https://wiki.hiwonder.com/projects/NexArm/en/ros-version/docs/1.%20NexArm%20User%20Manual.html)
- **S5** Hiwonder NexArm docs, 3. Motion Control (`servo.begin(Serial1, 1000000, 16, 17)`, position 0-4096, regs 0x28/0x29/0x2A/0x2E): [wiki.hiwonder.com/…/3_Motion_Control.html](https://wiki.hiwonder.com/projects/NexArm/en/esp32-version/docs/3_Motion_Control.html). NexArm source on Drive uses the same `HX_30HM.cpp/.h/_Def.h` (folder "02 Single Bus Servo Control → busservo_control"); its `HX_30HM_Def.h` is identical to `lib/HX_30HM/HX_30HM_Def.h` apart from a trailing newline
- **S6** Hiwonder product page: [hiwonder.com/products/hx-65hm](https://www.hiwonder.com/products/hx-65hm). Seen via search snippet only (0-1500 ↔ 0-360°, 115200, 0.3°); the page served a bot check
- **S7** OpenELAB reseller: [openelab.io/products/hx-65hm-bus-servo](https://openelab.io/products/hx-65hm-bus-servo) (0-1500, 115200, 12-bit sensor, ID 1)
- **S8** "Hiwonder Magnetic Encoder Bus Servo Communication Protocol Document.pdf", HX-65HM copy: [drive …/1Hmsi7T1kv8GEkKbITF-445BR3ByM4LnK](https://drive.google.com/file/d/1Hmsi7T1kv8GEkKbITF-445BR3ByM4LnK/view); HX-30HM copy: [drive …/1apU79TFK2Iq0GhBfh7gvL6g4uejXFi_0](https://drive.google.com/file/d/1apU79TFK2Iq0GhBfh7gvL6g4uejXFi_0/view). Identical MD5
- **S9** "HX-30HM Register List and Parameters.xlsx" (V3.7, `SMServo2.40-STM32-485(190225).bin`, fw 2.43; English version): [drive …/1IUT5fimFYT1l70BRHpmrZHuxPOGX1jWH](https://drive.google.com/file/d/1IUT5fimFYT1l70BRHpmrZHuxPOGX1jWH/view). Rows for regs 0-6, 19, 20, 33, 40, 42, 55, 65; sheet 2 (4096 steps, multi-turn not kept after power-off). Same content as the Chinese xls in [github.com/Hiwonder/hiwonder-servo-sdk](https://github.com/Hiwonder/hiwonder-servo-sdk)
- **S10** Hiwonder LeRobot NexArm driver: [github.com/Hiwonder-official/lerobot-nexarm `src/lerobot/motors/nexarm/nexarm.py`](https://github.com/Hiwonder-official/lerobot-nexarm/blob/main/src/lerobot/motors/nexarm/nexarm.py) (1 Mbps, `POSITION_MAX = 4095`, HX-30HM register layout). Hardware table: [github.com/Hiwonder/hiwonder-lerobot README](https://github.com/Hiwonder/hiwonder-lerobot)
- **S11** Third-party (secondary): [github.com/wrm8/Dual-arm-mango-harvesting-robot `ros2_ws/src/robot_arm_driver/config/arm_driver.yaml`](https://github.com/wrm8/Dual-arm-mango-harvesting-robot/blob/main/ros2_ws/src/robot_arm_driver/config/arm_driver.yaml)
- **S12** Feetech ST memory map (Waveshare rebrand): [docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)
- **S13** Feetech STS memory table (third-party analysis): [wiki.aifitlab.com/feetech-servo-motor-docs/feetech-sts-servo-memory-table-analysis](https://wiki.aifitlab.com/feetech-servo-motor-docs/feetech-sts-servo-memory-table-analysis)
- **S14** Feetech SC memory map (Waveshare): [docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation](https://docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation)
- **S15** Feetech SMSMB / SCSCL tables (third-party): [wiki.aifitlab.com SMSMB](https://aifitlab-wiki.super.site/feetech-servo-motor-docs/feetech-smsmb-servo-memory-table-analysis), [SCSCL](https://aifitlab-wiki.super.site/feetech-servo-motor-docs/feetech-scscl-servo-memory-table-analysis) (search snippets)
- **S16** ROBOTIS e-Manual, MX-28 (Protocol 1.0): [emanual.robotis.com/docs/en/dxl/mx/mx-28/](https://emanual.robotis.com/docs/en/dxl/mx/mx-28/); Protocol 1.0 status error bits (Range Error, Angle Limit Error): [emanual.robotis.com/docs/en/dxl/protocol1/](https://emanual.robotis.com/docs/en/dxl/protocol1/)
- **S17** Hiwonder bus servo protocol (LX/HTD, 0x55 header; angle limit command 20, 0-1000 = 0-240°), Purdue-hosted copy: [engineering.purdue.edu/…/servo bus protocol.pdf](https://engineering.purdue.edu/477grp4/Team/journal/img%20-%20Juho/week7/servo%20bus%20protocol.pdf) (search snippet)
- Local: `src/arm_control.py:23-38, 238-296`; `src/servo_json_bridge/servo_json_bridge.cpp:118-121, 366-405`; `lib/HX_30HM/HX_30HM.cpp:243-267`; `src/limits_backup.json`; project memory `hx30hm-multiturn-limits.md`
