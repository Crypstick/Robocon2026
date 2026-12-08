# HX-30HM position mode: making it as good as velocity mode

Covers:
- `lib/HX_30HM/` (`HX_30HM.cpp`, `HX_30HM_Def.h`)
- `src/servo_json_bridge/servo_json_bridge.cpp` (bench bridge) and `src/arm_control.py` (PC tool)
- `src/robot_slave/robot_slave.cpp` (robot arm via `sync_write_pos_ex`)

Researched 30 Nov 2026. Read only: nothing was written to a servo and no code was changed. Speed ceilings, voltage and the per-register Feetech comparison are in `hx30hm-speed-limits.md` and are not repeated here.

Labels used below:
- **Documented**: stated in a source listed at the end.
- **Inference**: my reasoning from the sources. It is not stated in any of them.
- **Bench**: needs the test with that number in §6.
- **Project**: observed on this project's hardware (from the task brief and project memory).

## 1. Summary

Velocity mode feels good mainly because it runs at **acc 20 (2000 steps/s²)** (`arm_control.py:78`). Every position move runs at **acc 3 (300 steps/s²)** (`arm_control.py:16`, `robot_slave.cpp:163`, `servo_json_bridge.cpp:67, 519`). At acc 3, a 1000-step move at "speed 1000" takes about **3.7 s** and never gets above about 550 steps/s. At acc 20 the same move takes **1.5 s**. Most of the "position mode is bad" feeling comes from this one number. It needs no firmware change.

The other position-mode problems each have a separate cause:

| Symptom | Most likely cause | Status |
|---|---|---|
| Slow, mushy moves that never reach the set speed | acc 3 (300 steps/s²) | **Documented** units plus arithmetic (§2.1) |
| Pose numbers change after a power cycle | The turn count is **not saved on power loss**, so any joint that was more than ±2048 steps from the 2048 calibration point re-reads a whole turn off | **Documented** by Hiwonder (§3). Some of the drift may also be physical sag with torque off: **Bench** T3 |
| Robot servos read torque 0 after boot | The single torque-on broadcast at boot (`robot_slave.cpp:270-273`) is sent with no check and never repeated | **Project** observation, cause **Inference** (§4.3) |
| Servo goes back to an old goal, or spins, after a mode change | Goal 42 and speed 46 are shared between modes. A position write to a servo still in mode 1 is a spin command | **Documented** register meanings (§4.4) |

## 2. What sets position-mode responsiveness and accuracy

### 2.1 Motion profile: acc (41), speed (46), time (44)

| Register | Meaning in position mode | Value 0 means | Source |
|---|---|---|---|
| 41 acc | Accel/decel ramp, **100 steps/s² per count**, 0-254 | **Max acceleration**, i.e. no ramp (Feetech) | xls reg 41 ("10 = 1000 steps/s²"). Waveshare ST map reg 41: "0 indicates maximum acceleration". The HX xls does not say what 0 means: **Bench** T1 |
| 46 speed | Top speed of the move, steps/s, 0-3400 | **No limit / max speed** | Hiwonder `register_table_en.md` 0x2E: "Position mode: max speed limit (0 = no limit)". Hiwonder `servo.py:242`: "If both are 0 the servo moves at maximum speed". Waveshare: "speed 0 by default indicates the maximum speed" (Phase bit 3; do not write Phase, see `hx30hm-speed-limits.md`) |
| 44 time | Move duration in ms (position mode); PWM duty in mode 2 | "0 = fastest", so the move is set by speed instead | Hiwonder `register_table_en.md` 0x2C. `servo.py:241`: "Specify either *speed* … or *time_ms*, not both". **But** the xls documents reg 44 only as PWM, and Feetech's SDK always writes 0 there (`SMS_STS.cpp` `WritePosEx`). **Keep it 0.** Time-based moves are unproven: **Bench** T2 |

Move time for a trapezoid profile (Feetech's own formula, `examples/SMS_STS/WritePos/WritePos.ino` delay comment): if the distance d ≥ v²/a, then t = d/v + v/a; otherwise the profile is a triangle, t = 2√(d/a), and the peak speed is √(a·d) < v.

| acc (count → steps/s²) | 1000 steps @ speed 1000 | 2000 steps @ speed 1000 | Peak speed reached (1000-step move) |
|---|---|---|---|
| 3 → 300 (current pose default) | **3.65 s** (triangle) | **5.16 s** (triangle) | **548 steps/s** |
| 20 → 2000 (velocity-mode jog) | 1.50 s | 2.50 s | 1000 |
| 50 → 5000 | 1.20 s | 2.20 s | 1000 |
| 254 → 25400 | 1.04 s | 2.04 s | 1000 |
| 0 → "max" (**Inference** from Feetech) | ≈ 1.0 s + motor limit | ≈ 2.0 s | 1000 |

(Arithmetic on the documented units, no-load. Under gravity load the real times are longer.)

So at acc 3 the `speed` values in the poses (`arm_control.py:45-61`) mostly have no effect. The joints are acceleration-limited, and their arrival times follow √distance, not the speed ratios. That also undoes the proportional-speed fix in `hx30hm-speed-limits.md` §1, because joints only arrive together when they actually reach their set speeds (**Inference**).

### 2.2 Closed-loop terms (EEPROM, saved write needed)

| Reg | Default | Effect | Source | Recommendation |
|---|---|---|---|---|
| 21 / 22 / 23 position P / D / I | 32 / 32 / 0 | Stiffness, damping, steady-state error | xls rows 21-23. Waveshare: P in 1/4 units, D in 1/8 | **Leave at default until §5 #1-#4 are done.** If a joint sags under gravity at rest, raise P in steps of 8 (40, 48) and watch for buzzing. Hugging Face LeRobot *lowers* P to 16 on Feetech STS3215 arms "to avoid shakiness" and keeps I 0 / D 32 (`so100_follower.py:158-162`, v0.3.3). That is a light arm with a different motor, so it is evidence that 32 is not low. An I term above 0 can remove steady droop but risks hunting: **Bench** T8 |
| 24 min startup torque | 16 (1.6 %) | Minimum PWM for small corrections | xls row 24 | Leave. Raise it (to 30-50) only if small corrections stall short of the target. **Inference** |
| 26 / 27 dead zone | 1 / 1 step | Error the servo ignores | xls rows 26-27 | 1 step = 0.088°. Already as tight as it gets. Raise it to 2-3 only if a joint buzzes while holding |
| 37 / 39 speed loop P / I | 10 / 10 | **Mode 1 only** | xls rows 37, 39 ("In constant-speed motor mode") | Not a position-mode lever. This is why velocity-mode tuning does not carry over |

### 2.3 Torque limits and protection

- **Max torque is reg 16 (NVS, default 1000 = 100 %)** (xls row 16). The library's `REG_MAX_TORQUE` is **48** (`HX_30HM_Def.h:24`, used by `write_max_torque`, `HX_30HM.cpp:476-483`). In Feetech STS, 48 is the RAM torque limit that is copied from 16 at power-on (Waveshare reg 48). **48 is not in the HX xls**, so whether it exists on this firmware is **Bench** T7. Nothing in this repo calls `write_max_torque` (checked with grep), so this mismatch is not causing the current problems.
- **Do not copy Hiwonder's SDK `torque_enable`.** It "enables torque" by writing 1000 to `MAX_TORQUE = 0x13` (`python/hiwonder/servo.py:23, 322-327`; `esp32/HiwonderServo.h:30`, `.cpp` `torqueEnable`). By the xls, 0x13 is **reg 19, protection control**, so that call would write 0xE8/0x03 into regs 19/20. The real torque switch is reg 40 (xls). The same SDK has the address shift already noted in `hx30hm-speed-limits.md` §3.
- **Overload protection (19 bit 5 on by default; 34/35/36 = 20 % / 2 s / 80 %)** (xls rows 19, 34-36). If the output stays above 80 % of max torque for 2 s, the servo drops to **20 % torque**. An arm joint holding a load near its limit would then **sag and seem to "lose" position** (**Inference** from the documented mechanism). Check it: status reg 65 bit 5 is printed as `err` by `armDebugPoll` (`robot_slave.cpp:887-910`). If it trips, reduce the load (counterbalance or a shorter pose) before you change 34-36. Do not clear bit 5 in reg 19: it protects the motor.

## 3. Multi-turn position across power cycles

**Documented:**
- The HX-30HM has a single-turn 12-bit magnetic encoder ("360° 12-bit", Hiwonder protocol PDF §1.0; `protocol_en.md` §1).
- **"multi-turn supported; turn count not saved on power loss"** (Hiwonder `docs/register_table_en.md` spec table; Chinese original `register_table.md:191`: "支持多圈，掉电不保存圈数"). These md files have known *address* errors (`hx30hm-speed-limits.md` §3). The statement is not an address, and it matches the encoder hardware, so treat it as reliable but confirm with T3.
- Writing 128 to reg 40 "calibrate[s] any current position to 2048" (xls reg 40; Waveshare reg 40). Feetech's SDK sends 128 **without unlocking** (`SMS_STS.cpp` `CalibrationOfs`, lines 134-137; example `CalibrationOfs.ino`). The bridge unlocks first (`servo_json_bridge.cpp:296-299`).
- Offset reg 31 is ±2047 with the sign in bit 11 (xls). On Feetech STS: **Present_Position = Actual_Position − Homing_Offset** (LeRobot `feetech.py:286`, v0.3.3). This answers the open sign question in `servo_json_bridge.cpp:173-174` for the Feetech family. For the HX it is an **Inference**.
- The factory angle limits 0/4095 clamp goals to one turn. A saved write of ±30719 enables multi-turn; 0/0 freezes the servo (**Project**). Feetech STS uses 0/0 to mean multi-turn (Waveshare reg 9), so the HX differs here.

**What happens at power-up (Inference from the above):** the servo reads (encoder angle − offset) folded into one turn. A joint that was at 5000 when power was cut reads about 904 after power-up (5000 − 4096). The next pose at 5000 then makes it drive a whole extra turn. A joint that stayed within ±2047 of its 2048 calibration point (raw 1 to 4095) reads the same number after a power cycle. This explains "offsets/positions differ after power-cycle even after 128" whenever a joint left that window. A second, independent cause is the arm physically dropping when torque cuts at power-off (**Inference**). T3 tells the two apart.

**How to make poses repeatable (ranked):**
1. **Keep every joint's working range inside one encoder turn, centred on 2048.** Put the joint at the *middle of its travel* and send 128 (`cali`, `servo_json_bridge.cpp:282`). Then every pose lies within about 100-3995 and nothing wraps. This works whenever a joint's travel is under about 340° of servo output, which is true for direct-drive arm joints (**Inference**). Then set the angle limits (9-12) to that range, e.g. 100/3995, instead of ±30719. The servo then refuses goals that would need a second turn, and that guards against a misread turn (**Inference**; the limits are **Project**-proven to clamp).
2. **If a joint truly needs more than one turn** (e.g. it is geared down): treat the servo as single-turn absolute and keep the turn count on the ESP32. Or re-home at every boot against a hard stop or switch: slow move (acc 5, speed 200) until present speed reg 58 ≈ 0 and load reg 60 rises, then send 128 or record the offset in software. There is no documented way to restore the turn count after power loss.
3. **Do not use the offset register for zeroing on top of 128.** Pick one: 128 writes reg 31 itself (**Documented**, Feetech). Writing 31 by hand afterwards (`zero`) moves the 2048 point again and can push a joint across the wrap (**Inference**).

## 4. Correct write sequence

### 4.1 Packet choice

| Method | Use | Source |
|---|---|---|
| WRITE (0x03) of 7 bytes at 41: acc, goal L/H, time L/H (0), speed L/H | One servo. This is Feetech's `WritePosEx` exactly; the bridge's `posEx` (`servo_json_bridge.cpp:35-45`) is correct | FTServo `SMS_STS.cpp` `WritePosEx`; xls 41-47 |
| SYNC WRITE (0x83) of 7 bytes at 41 for N servos | **Recommended for the arm**: one packet, every joint starts together, no replies | Hiwonder protocol PDF §1.3.6 and `protocol_en.md` §7: "prefer SYNC WRITE over REG WRITE + ACTION; SYNC WRITE has better real-time performance". `sync_write_pos_ex` (`HX_30HM.cpp:509-551`) is correct |
| REG WRITE (0x04) + ACTION (0x05) | Not needed; slower | same |
| Hiwonder's 6-byte block at 42 | Also valid, but leaves acc unchanged | Hiwonder protocol PDF §1.3.3 example |
| Library `write_pos_ex` / `write_reg_pos_ex` | **Do not use**: they put the position into the speed bytes (`HX_30HM.cpp:461, 503`) | code |

The bench bridge's `move` sends one WRITE per servo with `delay(20)` between them (`servo_json_bridge.cpp:64-71`). The last joint therefore starts about 60 ms after the first. Fine for bench testing; the robot already uses one sync write (`robot_slave.cpp:856`).

Position-mode speed must be **≥ 0**. The library sets bit 15 for a negative speed (`HX_30HM.cpp:536-540`). Bit 15 is the direction bit only in mode 1 (xls reg 33), so what a negative speed does in mode 0 is undefined.

### 4.2 Torque enable

- Reg 40 values: 0 off, 1 on, 128 calibrate (xls). Feetech adds 2 = damping (Waveshare); 2 is not in the HX xls, so do not use it.
- Before torque-on, set the goal to the present position. Otherwise the servo jumps to whatever reg 42 holds. The bridge already does this (`handleTorque`, `servo_json_bridge.cpp:505-525`); so do Hiwonder's `stop()` (`servo.py` `stop`) and the PC's `leave_velocity_mode` (`arm_control.py:491-510`).
- Whether a goal write turns torque on by itself is **not documented** for the HX. Feetech's examples never call `EnableTorque` before `WritePosEx` (`examples/SMS_STS/WritePos.ino`), which hints that it does on STS (**Inference**). On the robot, servos that read torque 0 suggest it does **not** on the HX (**Project**). Test it with **Bench** T5.

### 4.3 Recovering servos that missed torque-on (robot)

At boot the robot sends torque-on once, right after `servo.begin()` (`robot_slave.cpp:270-273`, `armTorqueOn` at :937-945). It sends it again only when the PC config *changes* (`armApplyConfig`, :997-1012). A servo that was still booting, or whose 12 V rail came up after the ESP32, never gets it (**Inference**, consistent with the **Project** observation). Fixes, ranked:
1. **Put torque into the move packet itself.** Sync-write **8 bytes starting at reg 40**: torque = 1, acc, goal L/H, time 0 0, speed L/H. Every target then also enables torque in the same packet, at no extra bus cost. This depends on the firmware accepting one write that spans 40-47 (**Inference**: it already accepts 41-47). **Bench** T6.
2. Or re-send the `armTorqueOn` broadcast on every `armApply` before the sync write. It is two small broadcast packets with no reply.
3. At boot, ping each arm ID until it answers, up to about 1 s, before the first torque-on.
4. Use `armDebugPoll` (reg 40 is already printed) to confirm torque = 1 after boot.

### 4.4 Servos left in velocity mode (mode 1)

- In mode 1, reg 46 is the run speed with the sign in bit 15 (xls reg 33). So the robot's normal `sync_write_pos_ex` (acc, goal, 0, **speed 1000**) to a servo left in mode 1 is a "spin at 1000 steps/s forever" command (**Inference** from the documented register meaning). Reg 33 is NVS, so a mode-1 servo stays that way after a power cycle (**Project**: mode switch is a saved write).
- The PC tool already checks and recovers (`check_modes` and `leave_velocity_mode`, `arm_control.py:491-525`). **The robot does not.** Add the same guard to `armApplyConfig` (`robot_slave.cpp:997`): read reg 33 for each ID, and if it is not 0, write speed 0 → read present → write goal = present → torque 0 → unlock 0x37 → 33 = 0 → lock → torque 1.
- The mode switch only took effect with torque off (**Project**: before that change, key presses drove the arm to the old goal). The bridge's `handleSetMode` sequence (`servo_json_bridge.cpp:411-426`) is the one to copy.
- Last resort: RESET (0x06) "restores factory defaults" (Hiwonder protocol PDF §1.3.8). It would also wipe mode, offset and the multi-turn angle limits (**Inference**), so re-apply them afterwards.

## 5. Recommendations, ranked

| # | Change | Where | Why / source | Confidence |
|---|---|---|---|---|
| 1 | **Raise position acc from 3 to 20-50** (start at 20, the same as velocity mode). Use 0 only after T1 confirms that "0 = max" is not too violent for the arm | `arm_control.py:16` (`ACC`) and any per-pose acc; `robot_slave.cpp:163` (`ARM_DEFAULT_ACC`); `servo_json_bridge.cpp:67` (fallback 3) and `:519` (hold write; acc only matters for stopping, keep it 3 or higher) | §2.1: 3 → 20 cuts a 1000-step move from 3.65 s to 1.5 s and lets the set speeds actually be reached. xls reg 41 units | **High** (arithmetic on documented units) |
| 2 | **Guarantee torque on the robot**: fold torque = 1 into the target packet (8-byte sync write at 40), or re-broadcast `armTorqueOn` before each `armApply` | `robot_slave.cpp:831-860` (`armApply`), `:937-945` (`armTorqueOn`), `:270-273` (boot) | §4.3 | High for the re-broadcast; the 8-byte form needs T6 |
| 3 | **Mode guard on the robot**: read reg 33 in `armApplyConfig` and recover any servo not in mode 0 | `robot_slave.cpp:997` | §4.4: a mode-1 servo turns every pose into a spin | High (documented register meaning) |
| 4 | **Re-calibrate with 128 at the middle of each joint's travel** and set limits 9-12 to that one-turn range instead of ±30719 | `cali` (`servo_json_bridge.cpp:282`), `set_limits`; robot config limits (`robot_slave.cpp:1020-1040`) | §3: the turn count is lost on power-off (Hiwonder doc). Staying within one turn makes power-up readings unambiguous | High for the cause; the fix needs T3 |
| 5 | Keep position speeds in 0..3400 and **scale pose speeds proportionally** (see the speed-limits doc). Consider speed 0 (= max) for "go now" moves | `arm_control.py:45-61` | §2.1; Hiwonder `servo.py:242` | Medium (0 = max is not bench-checked on the HX) |
| 6 | Watch status reg 65 bit 5 (overload) and load reg 60 while holding poses; counterbalance any joint above 80 % | `armDebugPoll`, `robot_slave.cpp:887-910` | §2.3; xls 19, 34-36 | Medium (inference about sag) |
| 7 | Only then tune P (21) in steps of 8, with D 32 and I 0. Saved write (unlock → write → lock) | new bench command | §2.2; LeRobot `so100_follower.py:158-162` | Low to medium: **Bench** T8 |
| 8 | Library hygiene: fix `write_pos_ex` / `write_reg_pos_ex` speed bytes (`HX_30HM.cpp:461, 503`). Mark `write_max_torque` (reg 48, `:476-483`) unverified. Make `ack()` skip an echoed TX frame (match the ID and require cmd byte = error byte, not the sent instruction) so reads used by `armFreeze` and the limit check are trustworthy on echoing boards | `lib/HX_30HM/HX_30HM.cpp` | code review; xls | High (bugs are visible in the code) |
| 9 | Bench bridge: send `move` as one sync write instead of per-servo writes 20 ms apart | `servo_json_bridge.cpp:56-78` | Hiwonder protocol PDF §1.3.6 | Low impact |

## 6. Bench tests (not executed)

Use one servo off the arm unless noted, on the bench bridge, with `lock 0x37 = 1` except where a saved write is the point of the test. Log regs 56/58/60/65/66 at ≥ 50 Hz with `regs`.

- **T1 acc and speed semantics.** Mode 0, start at 1048, goal 3048 (2000 steps). Runs: acc 3, 20, 50, 254 and 0, each at speed 1000; then acc 20 with speed 0. Record the time until 66 (moving) = 0 and the peak of 58. Expected (§2.1 table): about 5.2 / 2.5 / 2.2 / 2.04 s. acc 0 should be about the same as or faster than 254, and speed 0 should peak near 3400. If acc 0 is *slower* than acc 254, then 0 does not mean "max" on this firmware.
- **T2 time field.** acc 0, speed 0, time 2000 at reg 44 (7-byte write at 41), same move. Does it take about 2 s? Then repeat with speed 1000 and time 2000 to see which one wins. If neither run takes about 2 s, the time field is not implemented. Keep writing 0.
- **T3 turn count across power-off.** (a) `cali` at the current pose, then read 31 and 56 (expect 2048). (b) Move to 2048 + 3000 = 5048 with multi-turn limits. Read 56. Power off the servo rail only, with the horn free so nothing moves. Power on and read 56. Expected if the count is lost: about 952. Also read 31 to confirm the offset survived. (c) Repeat with a target of 3000 (inside one turn). Expected: about 3000 after the power cycle. (d) Repeat (b) on the assembled arm *with* load: any difference from (b) is physical sag.
- **T4 does 128 need unlocking?** Lock = 1, send 128, read 31, power-cycle, read 31 again. If it is kept, the bridge's unlock (`:296`) is unnecessary but harmless. If it is lost, keep the unlock.
- **T5 does a goal write enable torque?** Torque 0 (read 40 = 0). Sync-write a goal 500 steps away. Read 40 and 56. If the servo moves and 40 reads 1, then the boot torque-on is not needed for moves (but it is still needed to *hold* before the first move).
- **T6 8-byte write at 40.** With torque 0, sync-write {1, 20, goal, 0, 0, 1000} at address 40, length 8. Expected: 40 reads 1 and the servo moves with acc 20. Also try it with two IDs in one packet.
- **T7 reg 48.** Read 48-49 after power-on (expect 1000 if it mirrors 16). Write 300 (RAM) and push the horn by hand: is it weaker? Power-cycle and read again.
- **T8 gains (arm assembled).** Hold a pose with the worst gravity load. Log 56 − goal and 60 for 10 s at P = 32, 40, 48 (saved write, restore 32 afterwards), with D 32 and I 0, then I = 4 at P 32. Pick the lowest P with ≤ 3 steps of droop and no audible buzz. Abort if 65 is not 0 or 63 is above 60 °C.
- **T9 overload.** Same pose, run 30 s. If 65 bit 5 sets and 56 drops, the overload foldback is the cause of the sag (§2.3).
- **T10 boot torque.** Power the robot cold, with the ESP32 and servo rail together and then the servo rail 2 s late. Read 40 via `armDebugPoll`. A late rail giving 0 confirms §4.3.
- **T11 mode write with torque on.** Torque 1, saved write 33 = 1, read 33 back. If it is unchanged, the firmware ignores mode writes while torque is on, which confirms the torque-off order in `handleSetMode`.

## 7. Open questions

- Does acc 0 mean "maximum" on HX firmware 2.43 (T1)? And is the position-mode time field at 44 real (T2)?
- Does the HX firmware have anything like Feetech STS's factory-area acceleration registers 85/86 ("Maximum_Acceleration", "acceleration multiplier in effect when acceleration is 0"; LeRobot `tables.py`, v0.3.3)? They are not in the xls. **Do not write them.**
- Is reg 48 (RAM torque limit) implemented (T7)?

## Sources

- Hiwonder HX-30HM register list V3.7, firmware 2.43 (`HX-30HM寄存器列表及参数.xls`; local CSV export used: regs 9-12 undocumented, 16, 19-27, 31, 33-41, 42, 44, 46, 55-66), in [github.com/Hiwonder/hiwonder-servo-sdk](https://github.com/Hiwonder/hiwonder-servo-sdk)
- Same repo: `幻尔HX-30HM总线舵机通信协议文档.pdf` (protocol v1.0, 2025-09-25, §1.0, §1.3.3-1.3.8), `docs/protocol_en.md` (§7 timing), `docs/register_table_en.md` / `docs/register_table.md` (0x2C, 0x2E, spec table "turn count not saved on power loss"; addresses unreliable), `python/hiwonder/servo.py` (`move_to` docstring lines 241-242, `torque_enable` 322-327), `esp32/HiwonderServo.h/.cpp`
- Feetech official Arduino SDK [ftservo/FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino): `src/SMS_STS.cpp` (`WritePosEx`, `SyncWritePosEx`, `CalibrationOfs` 134-137, `unLockEprom`/`LockEprom`), `src/SMS_STS.h`, `examples/SMS_STS/{WritePos,SyncWritePos,WriteSpe,CalibrationOfs,ProgramEprom}.ino`
- Feetech ST memory map (Waveshare rebrand, secondary): [docs.waveshare.com ST map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation): regs 9/11, 18, 21-23, 31, 40, 41, 46, 48, 55
- Hugging Face LeRobot v0.3.3 (large Feetech STS3215 user, practice reference): [`src/lerobot/motors/feetech/feetech.py`](https://github.com/huggingface/lerobot/blob/v0.3.3/src/lerobot/motors/feetech/feetech.py) (`configure_motors` 222-230, offset sign 286), [`robots/so100_follower/so100_follower.py`](https://github.com/huggingface/lerobot/blob/v0.3.3/src/lerobot/robots/so100_follower/so100_follower.py) (158-162), `motors/feetech/tables.py`
- Local: `lib/HX_30HM/HX_30HM.cpp`, `HX_30HM_Def.h`; `src/servo_json_bridge/servo_json_bridge.cpp`; `src/arm_control.py`; `src/robot_slave/robot_slave.cpp`; `documentationMaterial/hx30hm-speed-limits.md`
