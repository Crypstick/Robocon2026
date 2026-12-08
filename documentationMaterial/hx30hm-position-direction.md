# HX-30HM position mode: why do joints move the wrong way?

Covers:
- `src/arm_control.py` (bench PC tool, velocity mode), `src/servo_json_bridge/servo_json_bridge.cpp` (bench bridge)
- `src/robot_slave/robot_slave.cpp` and `src/esp32_controller_armSeqTest.py` (robot arm, IDs 7, 10, 6, 11)
- `lib/HX_30HM/HX_30HM.cpp`, `lib/protocol/protocol.h`, `src/protocol.py`

Researched 30 Nov 2026. Read only: no code was changed and no servo was touched. This note builds on two earlier ones and does not repeat them:
- `hx30hm-position-mode-fix.md` ("fix doc"): acc 3 is too low, torque-on at boot, turn count "not saved on power loss" (§3), mode-1 leftovers (§4.4), bench tests **T1-T11** (§6).
- `hx30hm-speed-limits.md` ("speed doc"): register comparison with Feetech, including reg 18 Phase (§3).

Labels:
- **Documented**: stated in a source listed at the end.
- **Code**: read directly from this repo's source (file:line given).
- **Inference**: my reasoning. Not stated in any source.
- **Bench**: needs the test with that number in §5 (D-tests here; T-tests are in the fix doc).
- **Project**: observed on this project's hardware (from the brief or project memory). Not re-checked.

## 0. Verdict

1. **The encoding paths are clean.** Goal positions, angle limits and offsets use the same sign-magnitude encoding on the robot, the bridge and the PC. That encoding also matches Feetech's own SDK. No active path sends a wrong value (§3.1). The only library bugs, in `write_pos_ex` and `write_reg_pos_ex`, are in functions nothing calls.
2. **"Wrong direction" is almost certainly the "long way round", not a reversed motor.** The servo runs in **absolute** position mode: it drives in a straight line from the present count to the goal count and never looks for the short way (**Documented**: Waveshare reg 42, "Absolute position control method"; Hiwonder `register_table_en.md` spec table, "Position control range 0–4095 (absolute position)"). So any time the present count is a turn off from the count the poses were taught in, the joint goes the wrong way.
3. **Your own pose values sit on the wrap point.** `HOME` joint 2 = **248**, `REACH` and `RELEASE` joint 3 = **0** (`esp32_controller_armSeqTest.py:93-100`, `arm_control.py:45-52`). `ZERO_TARGET = 0` (`arm_control.py:20`) makes `z` put the current pose at 0, "the bottom of its 0-4095 limit". A joint whose working range straddles 0 is exactly the case where the power-up fold (fix doc §3) or a factory 0/4095 limit sends it a whole turn the wrong way. Causes 1-4 in the main session's diagnosis are all ways to land on this one geometry. **This is the most likely root cause** (**Inference**, confirmed or killed by D1 + D3).
4. **New cause on the robot: the e-stop can command 568.** On a bus that echoes its own TX, `read_pos` returns **568** (0x0238, the echoed "read 2 bytes at 0x38" request) or the *previous* servo's reply. `armFreeze` then sync-writes that as every joint's goal at acc 254 (§3.2, **Code**). This explains wrong-way moves **after an e-stop** only. Sequences (sync write, no reply) are not affected. The same bug makes `armDebugPoll` and the limit check print garbage, so do not trust robot-side reads until it is fixed.
5. **A reversed direction bit is unlikely.** Feetech's ST map has direction bits in reg 18 (Phase). The HX xls does not document reg 18, and none of this code writes it (**Code**). Poses are taught by reading the servos (teleop), so a mirrored mount cannot reverse a taught pose (**Inference**). D0 reads reg 18 to rule it out cheaply.

**Recommended fix (keeps position mode):** single-turn operation per joint, the way LeRobot runs Feetech arms. Do a 128 calibration at mid-travel, set limits 9-12 to that joint's real range (inside 0..4095), and re-teach the poses. Add a small software turn-correction only for any joint that truly turns past ±180° (wrist roll, or after velocity-mode jogging). Fix the `ack()` echo before relying on any robot read. Details in §4.

## 1. What "wrong direction" looks like for each cause

Before choosing a fix, log present position (56) and goal (42) during the bad move. The shape of the move tells the causes apart:

| Signature (from D1 logging) | Points to |
|---|---|
| Ends **exactly at the goal**, but went the long way (about 4096 − d steps instead of d) | Turn-count mismatch: causes A, B, C (§2) |
| Stops at **a limit value** (min/max of 9-12), not the goal | Clamp: cause D |
| Ends at **568**, or at **another joint's** position | Echo read: cause G (robot e-stop / freeze path only) |
| Ends at the goal by the short path, but the *pose* is in the wrong place | Offset changed since teaching: cause E |
| Runs away and never settles, or oscillates at full power | Feedback-phase inversion: cause F (very unlikely) |
| Starts moving the moment the mode changes, before any pose is sent | Old goal 42 or a mode-1 leftover (fix doc §4.4) |

## 2. Candidate causes

| # | Cause | Evidence for | Evidence against | Discriminating test |
|---|---|---|---|---|
| A | **Velocity-mode turn accumulation** (main-session #1). Jogging in mode 1 changes the multi-turn count. `leave_velocity_mode` sets goal = present (`arm_control.py:491-509`, via `move_simple` → `write_pos`, `servo_json_bridge.cpp:462-481`). The next pose then unwinds | Only shows up after velocity mode is used. Limits ±30719 allow counts far from 0..4095 (**Project**: memory, multi-turn works in mode 0). The leave sequence itself is correct; it just keeps the count it inherited | **Not documented** whether reg 56 counts turns in mode 1 or wraps 0..4095. Feetech's ST map says nothing about reg 56 in mode 1 (**Documented** gap, Waveshare reg 56). Arm joints with a hard range under one turn cannot gain a real turn, so this only matters for a continuous joint (wrist roll?) or a horn spun free on the bench (**Inference**) | **D2** |
| B | **Turn count lost at power-off** (main-session #2). The reading folds back into one turn at power-up | **Documented**: "turn count not saved on power loss" (Hiwonder `register_table_en.md` spec table; fix doc §3). Poses at 0 and 248 sit within 248 steps of the wrap (§0.3) | Only hits joints that were more than about ±2048 from the calibration centre, or that sit next to the fold edge. Which window the fold uses (0..4095 or centred on 2048) is not documented | Fix doc **T3** plus **D3** (fold window) |
| C | **Calibration point on the wrap** (new; makes B and D far more likely). `ZERO_TARGET = 0` (`arm_control.py:20`) and the `zero` command (`servo_json_bridge.cpp:212-245`) can put a joint's taught pose at 0. A joint at reading −5 then reads 4091 after power-up (or is clamped at 0 under factory limits) | `HOME` 248, `REACH`/`RELEASE` 0 on the robot poses. The comment at `arm_control.py:21` itself says 0 is "the bottom of its 0-4095 limit". LeRobot avoids exactly this by homing each joint to the half turn, 2047, at mid-range (**Documented**: `motors_bus.py` `set_half_turn_homings` docstring, v0.3.3) | Poses near 0 may be coincidence if the robot servos have offset 0 (raw). Check reg 31 | **D0** (read 31; non-zero means `z` or `cali` was used) and **D1** |
| D | **Goal clamped by angle limits** (main-session #3) | Limits really clamp (**Project**: memory, factory 0/4095 clamps). `armApplyConfig` writes ±30719 only when a new config arrives (`robot_slave.cpp:997-1040`) | All robot poses are 0..2930, inside both 0/4095 and ±30719 (`esp32_controller_armSeqTest.py:93-100`). So a clamp can only matter if a servo's limits are not what you think, or the *present* count is outside them. **Inference** | **D0** (read 9-12 on every servo), then D1: does the move stop at a limit value? |
| E | **Poses taught before a recalibration** (main-session #4). 128 or `z` rewrites offset 31 and shifts every reading | **Documented**: 128 "calibrate[s] any current position to 2048" (Waveshare reg 40). On Feetech, present = actual − offset (LeRobot `feetech.py` ~288) | Gives poses in the **wrong place**, usually reached by the short path. It reverses direction only for targets near the moved point, or when the shift pushes a pose across the wrap (then it is cause C) | **D0**: compare reg 31 now with the value at teaching time (if it was logged). Otherwise re-teach one pose with teleop (`t`) and compare it with the code |
| F | **Direction / phase bits** | Feetech ST reg 18: "BIT0 driver direction phase", "BIT7 position feedback direction phase"; reversing is "128+1=129" (**Documented**: Waveshare reg 18) | Reg 18 is **not** in the HX xls (speed doc §3), not in Feetech's `SMS_STS.h` defines, and not in LeRobot's code (it has a `Phase` table entry but never writes it). Nothing in this repo writes 18 (**Code**: grep). A flipped BIT7 alone gives runaway, not a clean move to the goal by the wrong path. Flipping both would just mirror the counts, and taught poses would still be self-consistent (**Inference**) | **D0**: read reg 18 on all servos. Equal values mean it is not the cause. **Never write it** |
| F2 | **Mirrored mount / pose copied between servos** | `arm_control.py` drives bench `ARM_IDS = [9, 1]` (`:14`) with the robot's 4-joint poses, so servo 1 gets joint 2's value 248 (`:45`, `first_n` at `:430-432`). A pose taught on one servo means nothing on a differently mounted one. If 9 and 1 ever drive one joint as a mirrored pair, they need opposite targets (`JOG_KEYS` "k" = +1/−1, `:84`, hints that this was tried) | The robot uses its own ID order 7, 10, 6, 11 with poses taught there (**Inference**) | Confirm which servos the bad move was seen on. If it was the bench pair, re-teach the poses for 9 and 1 with teleop |
| G | **`ack()` reads its own echoed TX frame** (robot bus, **Project**) | **Code**, §3.2: on an echoing bus, `read_pos` returns 568 or the previous servo's reading. `armFreeze` (`robot_slave.cpp:916-934`) writes that as the goal at acc 254. `armApplyConfig`'s limit read (`:1023-1028`) and `armDebugPoll` (`:887-911`) get garbage too | Normal sequences use sync write with no reply (`robot_slave.cpp:856`, `HX_30HM.cpp:509-551`), so they are not affected. The bench bridge's reads look sane to the user, so that board probably does not echo (**Inference**), although the comment at `servo_json_bridge.cpp:485` says ping "passes" on an echo | **D5** (read only). Also: does the bad move happen only after DPAD_DOWN (e-stop)? |
| H | **Negative speed in position mode** | Bit 15 of reg 46 is the direction only in mode 1 (fix doc §4.1) | Every pose speed is ≥ 0. `arm_clamp_speed` keeps the sign (`esp32_controller_armSeqTest.py:151-153`), and no pose has a negative speed (**Code**) | None needed |
| I | **Count overflow while jogging.** At 3400 steps/s, ±30719 is reached in about 9 s of continuous jog (**Inference**, arithmetic) | `JOG_SPEED = 3400` (`arm_control.py:77`) | What the firmware does past ±30719 (saturate, wrap, flag an error) is not documented | **D2** extended: jog past the limit on a free horn and watch 56 and 65 |

## 3. Code audit

### 3.1 Sign-magnitude paths (all agree)

| Path | Encoding | Where | Verdict |
|---|---|---|---|
| Robot sync write: goal + speed | `MASK_HOST(x, 15)`: magnitude + bit 15, little-endian (`endianness = 0`, `HX_30HM.h:99`) | `HX_30HM.cpp:4, 539-547` | Matches Feetech `SyncWritePosEx` ("Position[i] \|= (1<<15)", `SMS_STS.cpp`) **Documented** |
| PC → robot wire format | `int16` pos and speed (`"<hhB"`) | `protocol.py:33`, `protocol.h:53` | Two's complement on the radio link, converted once in the library. Consistent (**Code**) |
| Bench `posEx` (7 bytes at 41) | `signMag(v, 15)`, explicit little-endian | `servo_json_bridge.cpp:31-45` | Same bytes as the robot's per-servo block (**Code**) |
| Bench `move_simple` / `leave_velocity_mode` | Library `write_pos`, bit 15 | `HX_30HM.cpp:415-423` | Correct |
| Angle limits 9-12 | Bit 15 (`armSignMag`, `limit_bytes`) | `robot_slave.cpp:986-992`, `arm_control.py:224-230` | Matches the bench-proven bytes FF F7 FF 77 (**Project**: memory) |
| Offset 31 | `MASK_HOST(x, 11)`, ±2047 | `HX_30HM.cpp:405-413`, read `:586-602` | Matches LeRobot `Homing_Offset: 11` (**Documented**, `tables.py`) and the HX xls |
| Reads of 56 | `MASK_SERVO(x, 15)` | `HX_30HM.cpp:604-620` | Matches Feetech `ReadPos` ("Pos = -(Pos&~(1<<15))") **Documented** |
| `write_pos_ex`, `write_reg_pos_ex` | Position written into the speed bytes | `HX_30HM.cpp:461, 503` | Buggy, but **unused** (fix doc §4.1). Not a direction cause |

A side note on LeRobot: it does **not** sign-encode `Goal_Position` or `Present_Position` (its sign table lists only `Homing_Offset`, `Goal_Velocity` and `Present_Velocity`; `tables.py` ~203-207). It never leaves 0..4095, which is the single-turn design recommended in §4.

### 3.2 The echo bug, step by step (**Code**)

1. `general_read(id, 56, 2)` sends `FF FF id 04 02 38 02 chk`, which is **8 bytes**, and sets `rx_frame_length = 6 + 2 = 8` (`HX_30HM.cpp:238-243`).
2. Nothing clears the RX buffer before sending (`tx_frame_write`, `:104-132`). On an echoing bus the echo alone fills `rx_frame_length`, so `ack()` stops waiting (`:145-148`).
3. `unpack()` accepts the echo: the headers match, cmd 2 is ≤ `CMD_SYNC_READ` (`:68`), and the checksum is valid because it is our own frame. It **does not check the ID or that the frame is a reply** (`:37-94`). It also reads parameters without checking `available()` (`:72-74`).
4. `args[0..1] = 0x38, 0x02`, so `read_pos` returns **0x0238 = 568**. `error_byte` = cmd = 2 sets `bit_sensor`, but `read_pos` only checks `bit_tx` / `bit_rx` (`:611`), so 568 passes as a good reading.
5. The real reply stays in the buffer. The **next** read parses it first and so gets the **previous servo's** position.
6. `armFreeze` puts those values into goals at acc 254 (`robot_slave.cpp:921-932`): each joint goes fast to 568 or to its neighbour's angle. The limit check (`:1023`) gets `have = {9, 4, chk, ?}`, so it never matches and the limits are rewritten on every config change.

## 4. Position-mode solutions compared

| # | Solution | Fixes | Cost | Risks | Changes needed |
|---|---|---|---|---|---|
| S1 | **Single-turn per joint.** Put each joint at the **middle of its travel**, `cali` (128) → reads 2048, set limits 9-12 to the joint's real range (e.g. min/max taught by hand ± margin, all inside 0..4095), **re-teach every pose** | B, C, D. Also A for range-limited joints: a reading outside the limits becomes obvious. This is LeRobot's design: half-turn homing plus recorded range limits (**Documented**, `motors_bus.py` `set_half_turn_homings`, `record_ranges_of_motion`; `feetech.py` ~279-280 writes `Min/Max_Position_Limit`) | About 1 h: calibrate, teach the range, re-teach 7 poses | Every pose changes, so the old numbers are void. Only works for joints with under about 340° of travel (fix doc §3). Behaviour when present is already outside the limits is unknown: **D4** | `ZERO_TARGET = 2048` (`arm_control.py:20`). Use `cali`/`k` rather than `z`. `ARM_LIMITS` becomes **per joint** (`esp32_controller_armSeqTest.py:42`; `ArmConfigTail` has one `limMin/limMax` for all, `protocol.h:57`, `robot_slave.cpp:958, 1019-1036`, so the protocol needs per-ID limits, or set them once on the bench with `set_limits` and stop the robot rewriting them). Re-teach poses `:93-100` |
| S2 | **Software turn offset per joint** ("fold"). After boot and after leaving velocity mode, read p. Compute `k = round((p − centre_j) / 4096)`. Send `goal = pose + 4096·k` | A (continuous joints), B | Small code: one table of `centre_j`, one read per joint | Needs a **trustworthy read** (G fixed first on the robot). Wrong if a joint's real range is wider than ±2048 around `centre_j` | Bench: `arm_control.py` `move()` `:413-427` and after `leave_velocity_mode` `:508`. Robot: `armApply` `:845-853` with a `k[]` from a validated read at boot / config |
| S3 | **Nearest-equivalent unwrapping** (choose the goal ± 4096·k closest to present) | A, B for continuous joints | Tiny | **Dangerous for range-limited joints**: `TO_UNCAPPER` → `HOME` joint 2 is 2930 → 248 = 2682 steps, which is more than half a turn. Nearest-equivalent would choose 4344 and drive the other way through the hard stop or cables (**Inference**, arithmetic). Use only on a joint with no stops | Same places as S2, per joint opt-in |
| S4 | **Re-zero turn count after velocity mode** by power-cycling the servo rail | A (if the fold window matches the poses) | Free, manual | Arm drops when torque is lost. The fold window is unknown (D3). Not usable mid-match | None (procedure) |
| S5 | 128 after velocity mode | — | — | **Rejected**: it rewrites offset 31 to wherever the joint happens to be, so all poses move (cause E), and it wears EEPROM | — |
| S6 | **Re-home at boot** against a hard stop or switch (fix doc §3 option 2) | B, E, any drift | Moderate: a slow homing move per joint at boot | A homing move at power-up with an unknown count must itself avoid the long way: drive with velocity mode or small relative steps, not an absolute goal | New boot routine in `robot_slave.cpp` `setup()` `:270-273` |
| S7 | **Fix `ack()` echo** (robot) | G; makes S2/S6 and every robot read trustworthy | Small library change | Low | `HX_30HM.cpp`: flush RX before TX (`:104-131`), then either drop the first `frame_len` echoed bytes or, in `unpack`, reject frames whose ID differs or whose length/cmd equals the sent request. `read_pos` should also reject `error_byte` values that are really an instruction code. Until then, `armFreeze` should write **goal = last commanded target**, not a read (`robot_slave.cpp:916-934`), and range-check reads (e.g. reject 568 and anything outside the limits) |
| S8 | **Software sign flip for a mirrored servo** (`pos_servo = 2·centre − pos_joint`) | F2 only | Tiny | Only correct if poses are computed rather than taught. Taught poses are already in servo coordinates | Per-ID `invert` flag in `move()` / `arm_tick` |
| S9 | Write Phase reg 18 | F | — | **Rejected**: undocumented on HX and bricking risk (speed doc §3, §5 #7) | — |

## 5. Recommendation and shortest test sequence

**Ranked:**
1. **Diagnose first with D0 → D1** (about 10 minutes, nearly read-only). They decide between turn/wrap (A-C), clamp (D), offset (E) and echo (G).
2. **S1 single-turn calibration** for every range-limited joint, with `ZERO_TARGET = 2048` and re-taught poses. This removes the wrap from the working range, so neither the lost turn count nor a factory limit can reverse a move. It is the design LeRobot uses on Feetech arms.
3. **S7 echo fix**, plus `armFreeze` holding the last commanded target instead of a read. Do this before trusting any robot-side read, and before S2.
4. **S2 software turn offset** only for a joint that truly needs more than ±180° (wrist roll) or is jogged in velocity mode. Not S3, because joint 2's 2682-step move breaks it.
5. Keep velocity mode a bench tool. On the robot, follow the mode-1 guard in fix doc §4.4.

**Shortest test sequence** (bench bridge + `arm_control.py`. The robot ESP32's `DEBUG 1` RX lines serve D5):

- **D0 Snapshot (read only, no motion).** `regs` for each ID: addr 9 len 4 (limits), 18 len 1 (phase), 31 len 2 (offset), 33 len 1 (mode), 42 len 2 (goal), 56 len 2 (present). Expected for "healthy": mode 0, limits as intended, reg 18 the same on every servo, goal ≈ present. **Any servo with offset ≠ 0 and a pose within about 300 of 0 or 4095 → cause C is live.** Different limits on one servo → D. Reg 18 differing → F (stop and report; do not write it).
- **D1 Capture one bad move.** Torque on, holding. Read 56 and 42. Send the failing pose. Poll `read` every 100 ms until it stops (`r` repeatedly, or a small loop). Read 56 and 65. Classify with the §1 table. Note the start and end counts: long way to the exact goal means a turn mismatch; stopping at a limit value means a clamp; 568 means echo.
- **D2 Does mode 1 accumulate turns?** One servo off the arm, horn free, limits ±30719. In mode 0 at 2048, read 56. Enter `g`, jog one way for about 2 s at 3400 (about 1.7 turns), stop, read 56 (`spin_status` prints it), leave with Enter, read 56 again. **Expected if A is real:** about 2048 + 6800, the same before and after leaving. If it reads 0..4095 in mode 1 but a large number in mode 0 (or the other way round), the leave sequence is copying the wrong count. To cover cause I: jog for more than 9 s and watch whether 56 saturates at 30719, wraps or sets reg 65.
- **D3 Fold window** (extends fix doc T3). Calibrate at 2048 (`k`). Move to **−300** (limits ±30719). Power-cycle the servo rail only. Read 56. **3796 means the fold is 0..4095**, so any joint taught near 0 is broken by every power cycle (cause C confirmed). −300 would mean a centred window. Repeat at 4396.
- **D4 Wrap behaviour with single-turn limits.** Saved limits 0/4095 (`b` restores the factory bytes), power-cycle. Go to 4000 at speed 300, then goal 100. **Expected (absolute mode): it travels down through 2048, the long way.** Then, with present at 4000, save limits 100/3995 and send goal 2048, to see what happens when present is outside the limits (S1 risk). Restore ±30719 or the factory value afterwards.
- **D5 Echo check on the robot (read only).** With the arm idle, trigger one `armFreeze` (DPAD_DOWN) **with the arm clear and supported**, or better, add nothing and watch the existing `DEBUG` `RX:` lines from `armApplyConfig`'s limit read at boot. An RX line equal to the request (`FF FF id 4 2 9 4 …`) proves the echo. Then the freeze goal would be 568 / a neighbour's value, which `arm n=` and the `POLL` output (if enabled) would show.

Stop after D0, D1 and D3 if they already show cause C. S1 fixes it whichever of A or B is also present.

## Open questions

- Does reg 56 count turns in mode 1 (D2)? Not documented by Hiwonder or Feetech.
- Power-up fold window: 0..4095 or centred (D3)?
- Firmware behaviour when present is outside the angle limits, and past ±30719 (D2, D4)?
- Were the robot's poses taught with offset 0 (raw) or after `z` with `ZERO_TARGET = 0`? D0 reg 31 answers this.
- Which joints, if any, are continuous (need S2)?

## Sources

- Hiwonder SDK [github.com/Hiwonder/hiwonder-servo-sdk](https://github.com/Hiwonder/hiwonder-servo-sdk): `docs/register_table_en.md` spec table (~lines 186-191: "multi-turn supported; turn count not saved on power loss", "Position control range 0–4095 (absolute position)"); `HX-30HM寄存器列表及参数.xls` V3.7 (via the speed doc §3: reg 18 absent, 31 sign bit 11, 33 modes)
- Feetech ST memory map (Waveshare rebrand): [docs.waveshare.com ST map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation): reg 9/11 ("In multi-turn absolute position control, this value is 0"), reg 18 Phase bits 0-7, reg 31, reg 33, reg 40 (128), reg 42 ("Absolute position control method", "BIT15 is the direction bit"), reg 56
- Feetech official SDK [ftservo/FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino): `src/SMS_STS.h` (no reg 18 define), `src/SMS_STS.cpp` (`WritePosEx`, `SyncWritePosEx`, `ReadPos` bit-15 handling, `CalibrationOfs`)
- Hugging Face LeRobot v0.3.3: [`motors/feetech/tables.py`](https://github.com/huggingface/lerobot/blob/v0.3.3/src/lerobot/motors/feetech/tables.py) (control table incl. `Phase` 18, sign table ~203-207), [`motors/feetech/feetech.py`](https://github.com/huggingface/lerobot/blob/v0.3.3/src/lerobot/motors/feetech/feetech.py) (offset sign ~288, half-turn homing ~285-294, limit writes ~279-280), [`motors/motors_bus.py`](https://github.com/huggingface/lerobot/blob/v0.3.3/src/lerobot/motors/motors_bus.py) (`set_half_turn_homings` ~690-702, `record_ranges_of_motion` ~722-739, software `drive_mode` inversion ~785-822)
- Local: `lib/HX_30HM/HX_30HM.cpp`, `HX_30HM.h`, `HX_30HM_Def.h`; `src/servo_json_bridge/servo_json_bridge.cpp`; `src/arm_control.py`; `src/robot_slave/robot_slave.cpp`; `src/esp32_controller_armSeqTest.py`; `lib/protocol/protocol.h`; `src/protocol.py`; project memory `hx30hm-multiturn-limits.md`; `documentationMaterial/hx30hm-position-mode-fix.md`, `hx30hm-speed-limits.md`
