# Robocon2026

**new clone? do [SETUP.md](SETUP.md) first** (install pioarduino, build, find your COM port, flash, python venv). this readme is what everything is and how to use it.

## what this is
```
xbox controller ──usb── pc: src/esp32_controller_armSeqTest.py ──serial── esp32 #1: pc_master
                         │  (rerun viewer + data.rrd)                          │
                         │                                                  ESP-NOW (radio)
                         │                                                     │
                         └──────── telemetry comes back the same way ──── esp32 #2: robot_slave (on the robot)
                                                                               ├── CAN ──────── 4x odrive s1 (drive motors)
                                                                               ├── BusLinker ── HX-30HM arm servos
                                                                               └── I2C ──────── navX2 imu (yaw)
```
- the pc script reads the controller, runs the arm sequences and sends one binary packet every 20 ms (drive command, arm target, arm config).
- `pc_master` is a dumb relay: serial in, radio out, and back. it never looks inside the packets.
- `robot_slave` does the x-drive maths, field oriented drive + heading lock with the imu, talks to the odrives over CAN, moves the arm servos and sends telemetry back.
- no controller packets for 1 s, or an odrive stops sending heartbeats = the robot stops driving. the arm holds where it is.

## repo map
| thing | what it does |
|---|---|
| `src/esp32_controller_armSeqTest.py` | **the controller script.** controller -> robot, arm poses / sequences / button macros, rerun logging. also drives the simulator |
| `src/protocol.py` | binary messages on the pc side. mirror of `lib/protocol/protocol.h`, change both together. `py src/protocol.py --selftest` checks it |
| `src/arm_control.py` | bench servo tool: type keys in the terminal to run poses, read positions, teach poses, set limits. talks to `servo_json_bridge` |
| `src/pc_master/` | firmware for the esp32 plugged into the pc |
| `src/robot_slave/` | firmware for the esp32 on the robot |
| `src/servo_json_bridge/` | firmware for an esp32 wired to the servos, used by `arm_control.py` (json over usb serial) |
| `src/board_test/` | firmware that checks the robot board's solder joints (CAN, BusLinker, I2C) |
| `src/servo_set_id/` | firmware that gives a new HX-30HM servo its ID |
| `legacy/esp32_controller_ESPNOW.py` | old json version of the controller script. **doesnt work with the current firmware**, kept for reference |
| `src/limits_backup.json`, `src/reg_dump.json` | written by `arm_control.py` (a / A backup, d dump) |
| `lib/protocol/protocol.h` | binary protocol shared by `pc_master` and `robot_slave` |
| `lib/HX_30HM/`, `lib/navX/` | servo library and navX headers (vendored) |
| `sim/` | mujoco driving simulator, alone or with 3 more players on their phones, see [simulator](#b-simulator) |
| `legacy/` | old arduino IDE sketches (json protocol pair, servo prototype). not built |
| `documentationMaterial/` | protocol spec, servo notes, motor specs, see [more docs](#more-docs) |
| `platformio.ini` | firmware build config, one env per firmware |
| `requirements.txt` | python packages for the venv |
| `data.rrd`, `data_prev.rrd` | last two controller runs, recorded by rerun |

## how to use

### a. drive the robot
1. flash `pc_master` to the esp32 you plug into the pc, and `robot_slave` to the robot esp32 (see [SETUP.md](SETUP.md)). **both must be flashed from the same commit**, the packet layout has to match.
2. find the COM port of `pc_master` (device manager -> ports) and put it in `SERIAL_PORT` at the top of `src/esp32_controller_armSeqTest.py`.
3. plug in the xbox controller, power the robot, then
    ```powershell
    .venv\Scripts\activate
    py src/esp32_controller_armSeqTest.py
    ```
4. the rerun viewer opens by itself. ctrl+c to quit.

if you swap either esp32 for a different board, the radio MACs are hard coded: `slaveAddress` in `pc_master.cpp` is the robot's MAC, `masterAddress` in `robot_slave.cpp` is the pc one's. `robot_slave` prints its own MAC on boot.

#### controls
| input | does |
|---|---|
| left stick | drive (translate) |
| right stick left/right | rotate |
| left trigger | `PICK_UP` (lift, then to the uncapper. slim block: it just lifts). **wrongly reads as slim? press it a 3rd time in a row** and it goes to the uncapper anyway (`SLIM_IGNORED_AFTER`) |
| left bumper | **while a sequence is running** (eg. an uncap about to fail): stop it, stop the unscrew, open, so the bottle drops back into the holder. otherwise: right after left trigger (arm at `TO_UNCAPPER_2`) and gripping: `UNCAP_BOTTLE`. after a let-go it only opens: **right bumper, then left bumper** retries the uncap. right after B (a deposit): open, then flick the wrist up (`FLICK_UP`, `FLICK_SPEED`, `FLICK_ACC`, `FLICK_DELAY`). anywhere else: open the gripper all the way |
| right trigger | `PUT_DOWN` (back to home, **keeps hold** of the bottle: left bumper lets go). after the unlidder: `GO_HOME_FROM_UNLIDDER` (backs out first) |
| right bumper | `GRIP` (close until it grips, then keep squeezing) |
| A | `ROTATE_GRIPPER` (`ROTATE_GRIPPER_1` / `_2` in turn) |
| B | deposit: from the uncapper `GO_DEPOSIT_FROM_UNCAPPER`, from the unlidder `GO_DEPOSIT_FROM_UNLIDDER`, anywhere else `LIFT_DEPOSIT` |
| right stick click | `UNLID_SEQ` (gripper squeezes at full torque first, `SQUEEZE_HARD`). runs when you let go of the stick |
| **both sticks clicked** | [manual mode](#manual-mode) on / off |
| dpad right / left | uncapper test: spin one way / the other until your next press |
| dpad down | **arm e-stop**: stops every macro, servos freeze where they are |
| dpad up | clear the e-stop (nothing on the arm works until you do) |
| back (view, left) | zero the yaw. do it facing away from you, then stick up = away from the driver |
| start (menu, right) | clear odrive errors |
| Y | toggle field oriented (the default: stick up = where it faced when the yaw was zeroed) <-> robot relative (stick up = the robot's front). `ROBOT_RELATIVE_AT_START` picks the start mode, `DRIVE_FRONT_OFFSET` turns which side is the front on the real robot (-90 now; the simulator ignores it) |

- one press or one trigger tap runs the whole macro, you dont have to hold it.
- **the newest press always wins**: it stops whatever sequence is running (and the robot's unscrew), drops what that sequence still had waiting, then runs its own macro from wherever the arm is now. a macro that backs out first (B / right trigger from the uncapper or unlidder) still does, because it picks by the last pose sent.
- the macros are set in `BUTTON_MACROS` in the script, see [editing the arm](#editing-the-arm).

#### manual mode
click both sticks to move the arm by hand, click both again to go back to driving. **driving is locked** while its on. also works in the simulator, and on the bench with `m` in `arm_control.py`.
| input | does |
|---|---|
| left stick | left/right = shoulder, up/down = elbow |
| right stick | left/right = wrist rotate, up/down = wrist down |
| left / right trigger (hold) | gripper opens / closes, stops when you let go |
| left bumper | open all the way |
| right bumper | `GRIP`: close until it grips, keep squeezing |
| dpad left / right | nudge the joint you moved last by `MANUAL_NUDGE` steps |
| dpad down / up | e-stop / clear, same as always |
| back, start, Y | same as always |
| A, B, X, one stick click | nothing |

- a joint moves at a fixed speed while you hold the stick and stops when you let go. each stick only moves the axis you push harder.
- **triggers to position, right bumper to hold**: closing on something with the trigger is a normal move, so the stall watch can cut the gripper's torque and drop it.
- going in stops whatever sequence is running and holds the arm. the gripper keeps its grip. after going in or out (or an e-stop) the sticks do nothing until they are back in the middle.
- the last pose (B, right trigger and left bumper pick by it) is forgotten only if you turned the shoulder with the stick. so inside the unlidder, use the dpad for small shoulder moves, or move the arm clear before going out.
- if the robot hears nothing from the pc for 0.3 s it freezes the joints that were moving (needs `robot_slave` flashed from this version. with older firmware they run on to the end of their range).
- settings: the `MANUAL_...` block at the top of both scripts. `MANUAL_RANGE` (how far each joint goes, from the working poses), `MANUAL_SPEED`, `MANUAL_DIRECTION` (joint goes the wrong way? flip its 1 / -1).
- the ranges are per joint, so they **dont stop the arm hitting the robot** in a bad combination. on the robot a nudge can go past the range, and a joint that starts outside its range goes back to the end of it when you push outwards.

#### what the messages mean
| message | means |
|---|---|
| `recording to ...data.rrd` | this run is being saved. the run before is moved to `data_prev.rrd` |
| `Serial error: ... retry in 2s` | wrong COM port, or something else has it open (serial monitor, arm_control) |
| `No controller detected` | xbox controller not plugged in / not on |
| `robot up 12.3 s, last reset: ...` | first telemetry from the robot came in |
| `BusLinker ok: all arm servos answering` | every servo in `ARM_IDS` replies |
| `ARM SERVOS NOT ANSWERING: id ...` | those servos dont reply: BusLinker wiring, power, or the wrong ID |
| `NO HEARTBEAT from TRodrv1 ...` | that odrive is off or its CAN wire is out |
| `CAN BUS-OFF ...` / `robot's CAN frames are failing` | CAN wiring / GND / terminators, or all odrives off |
| `IMU I2C: timeout / stuck bus` | navX wiring or pull-ups |
| `TRodrv1: 0x... DC_BUS_UNDER_VOLTAGE` | odrive error, decoded. start clears it |
| `BLodrv3 SPINOUT_DETECTED, last 1.0 s: lowest mech ... with elec ...` | written after a spinout / current-limit error: that motor's worst electrical vs mechanical power and peak Iq over the last second, with its velocity command and estimate. plots: `robot/motors/<name>/power`, `/iq`, `<name>-cmd` |
| `BLodrv3: spinout zone: mech ... < ... while elec ... > ...` | that motor was past both spinout thresholds (or over `CURRENT_HARD_MAX`) even if the odrive didn't trip. set the spinout thresholds per odrive in `src/odrive_settings.py` (`NODE_CONFIG`) to get this and the threshold lines |
| `no Get_Powers / Get_Iq replies from ...` | that odrive doesn't answer the power / current requests: its power plots stay empty |
| `NO TELEMETRY from the robot for 1 s` | robot reset, froze, or out of radio range |
| `ROBOT REBOOTED: ...` | robot esp32 restarted, with the reason |
| `robot telemetry is N B, this script expects M B` | robot firmware is from another commit: flash `robot_slave` again |
| `gripper: GRIPPED (load 640, stopped at 2300)` | grip result. the stop position is what `SLIM_BLOCK_POS` compares |
| `ARM SERVO STALLED: id 9 ... TORQUE CUT` | that servo strained without getting closer to its goal, so the robot cut its torque. its limp (a shoulder / elbow drops) until its next pose |
| `arm servo id 9 stopped short of its goal with low load` | it stopped before the goal but wasnt straining (angle limit clamping it?). still holding |
| `[master] ...` | messages from `pc_master` itself |

#### rerun plots
everything is logged under `robot/`:
- `robot/motors/*` wheel speeds, `robot/errors/*` and `robot/states/*` per odrive
- `robot/heading/target`, `yaw`, `correction` (heading lock)
- `robot/can/*` bus state, error counters, `odrv_silent`
- `robot/grip/load`, `state`, `pos` (use these to tune `GRIP_LOAD` and `SLIM_BLOCK_POS`)
- `robot/arm/missing`, `robot/arm/stalled`, `robot/arm/short`, `robot/arm/cap_state` (0 idle, 1 running, 2 lid off, 3 jammed, 4 timed out, 5 stopped, 6 turns done), `robot/imu/i2c_err`, `robot/cmd` (stick input)
- `logs` all the text messages above

open an old run with `rerun data.rrd` (or `data_prev.rrd`) with the venv active.

debug prints: set `PRINT_COMMANDS` / `PRINT_TELEMETRY = True` at the top of the script. printing every tick slows the loop, so leave them off normally.

### b. simulator
practice driving on the full tsuyama field (built from the official field drawing, `31th_field_high_english.pdf`) with your real controller script. the sim stands in for `pc_master` + `robot_slave`: same packets over TCP instead of COM9, so your poses, macros, grip logic, e-stop and rerun plots all run like on the robot.

![operator view](sim/view_operator.png)

#### run it
first time only, in the `Robocon2026` folder:
```powershell
py -m venv .venv
.venv\Scripts\activate
py -m pip install -r requirements.txt
```
then two terminals, both in the `Robocon2026` folder:
```powershell
# terminal 1: the field opens and waits for the script
.venv\Scripts\activate
py sim/run.py
```
```powershell
# terminal 2: your xbox controller drives the sim
.venv\Scripts\activate
$env:ROBOCON_SIM=1
py src/esp32_controller_armSeqTest.py
```
- without `ROBOCON_SIM=1` the script opens the COM port like normal. the variable stays set in that terminal, so open a new terminal (or `Remove-Item Env:ROBOCON_SIM`) before driving the real robot.
- the sim survives the script restarting, so you can edit poses and rerun the script without closing the field.

#### keys (sim window)
| key | does |
|---|---|
| F7 | field text on / off (`SHOW_FIELD_LABELS` in `sim/config.py` for the start) |
| F8 | text panels on / off, countdown and messages stay (`SHOW_HUD`) |
| F9 | new match (new random drop) |
| F10 | retry: robot back to its start area, clock keeps running (rule 4-6-1) |
| F11 | pause (practice only) |
| `[` / `]` | cameras: operator (default) / top / chase / arm close-up |
| Esc | free mouse camera |

controller works the same as on the robot ([controls](#controls)). you start in your team's start area (`MY_TEAM` in `sim/config.py`: blue = area 2, top right on the drawing) and watch from your operator area, at the `OPERATOR_EDGE` side of that corner. the robot starts facing away from you, so zero the yaw (back) straight away, like at the competition. the top camera shows the field the same way up as the drawing.

#### play together (phones over tailscale)
up to 4 people on one field, one robot per corner, everyone fights over the same items and has their own score. the host drives with the xbox controller on their computer; the other 3 drive from their phones. everyone watches the host's screen (a tv helps): one window, split 2 x 2, each team's operator view in its own quarter.

once:
1. the host computer: the `.venv` setup above.
2. every phone and the host: install [tailscale](https://tailscale.com/download), log in to the same account. (on the same wifi as the host it works without tailscale too.)

then, on the host:
```powershell
py sim/host.py --team blue
```
it opens the window, starts your controller script (with the xbox controller, recording to `data.rrd` as usual) and prints the address for the phones, like `http://100.x.y.z:8080`. on each phone: open that address in the browser, tap a free team, turn the phone sideways.

- the phone shows a full xbox pad, every button labelled with what it does (read from `BUTTON_MACROS` in the host's controller script). LT and RT are strips: slide down for more. LS and RS are the stick clicks: both together = manual mode. **full screen** on the team page hides the browser bars (android; on iphone: share > add to home screen).
- for each phone the host runs its own copy of the controller script (`CONTROLLER_SCRIPT` in `sim/config.py`), reading that phone instead of an xbox controller (`sim/pad/XInput.py`), so every robot behaves like the real one. the copies record nothing and open no rerun viewer. what a copy prints shows under its team's view.
- you start in a lobby and can drive around. **F9 starts the match**: everyone goes back to their corner, the items drop again and the same countdown runs. 2 or 3 players works too, free corners show the address.
- keys (host's window): F9 new match, F10 retry your robot, F1-F4 retry the robot in that quarter (top left, top right, bottom left, bottom right), F11 pause, F5 start your script again after it stopped, F7 field text (off at the start: it slows the window), F8 text panels.
- `--no-script`: the host starts your script yourself instead (`$env:ROBOCON_SIM=1`, as when alone), eg to restart it often.
- a phone that sleeps or loses signal: its robot's inputs count as let go after 0.5 s (`PAD_RELEASED_AFTER`), so it stops. reopening the page gets the same team back. after 60 s away (`LAN_PLAYER_LOST_AFTER`) or **leave team**, the team is free again and its script copy stops.
- joining during a match: you watch, and play from the next one.
- the first time, windows firewall asks the host about python: allow it. if you clicked it away and phones can't open the page, allow python in "allow an app through firewall" (private **and** public networks; tailscale can count as either).
- robots are solid and push each other (arms pass through). a hard hit shows a message under both views, there is no automatic penalty (`BUMP_SPEED`).
- scoring: an item in the right bin scores for that bin's team, whoever put it there. wrong, unseparated and dumped items cost the team that gripped them last. results go to `sim/results_lan.csv`, one row per team.
- wheel and servo speeds are capped by the sim (`WHEEL_SPEED_MAX`, `SERVO_MAX_SPEED`).
- the phone's top line shows its ping to the host. if tailscale can't connect directly it goes through a relay and is slower: `tailscale ping <phone>` on the host says which.

#### what is simulated
- drive: the x-drive mixing, field oriented drive and PD heading lock, ported from `robot_slave.cpp` (`slave.py`). wheels ramped at 15 turns/s² (`WHEEL_RAMP`; the odrive config below says 10).
- arm: joints follow your poses and speeds. the gripper hangs straight down at HOME (`HAND_PITCH`, `HAND_LEN`), so flat wooden blocks are gripped from above; wrist_rotate turns it about that vertical axis. gripping is simplified: close (GRIP) with an item between the jaws and it snaps on. the jaws stop at its width, so `if_slim` still finds the slim block.
- uncapper: releasing a 500 ml bottle at the funnel (TO_UNCAPPER + OPEN) clamps it there, cap down. after servo 22 turns 1.5 turns, or 1.5 s, the cap drops into the basket. GRIP at the funnel takes the bottle back out.
- basket: PICK_BASKET (LIFT then TO_BASKET: the shoulder stays, the boom swings back over) puts the gripper over it. OPEN there drops the item into the free slot nearest the jaws (2 x 2 per layer, `BASKET_GRID`); GRIP there takes the item in the slot nearest the jaws.
- field (appendix 1): 5400 square. combustible bins along the top side, plastic on the right, lithium-ion batteries at the bottom, recyclable on the left. each side has 4 team bins (250 wide, 380 deep, 204 tall, team number shown as dots) in the drawing's order, with closed 320 gaps between them and a 12 mm sorting plate in front. the rest of the 400 edge band is the hatched slope, rising to 200 mm at the edge, and the robot stops against it. there are four 600 start areas and the 1200 waste scattering area; items drop inside its 1000 frame.
- scoring (rule 4-5): +1 correct, -2 wrong, -5 battery wrong, -2 unseparated (capped bottle, cup with its lid), set multiplier (n+1), -10 once for dumping, -5 false start. results go to `sim/results.csv`.

#### guesses to correct in `sim/config.py`
- **arm geometry**: positions come from Robot V2 in fusion: turntable at the chassis centre, uncapper 140 mm to its right, storage tray 146 mm behind, HOME faces straight ahead, TO_UNCAPPER turns the turntable 90° to the uncapper (`SHOULDER_RATIO`). the arm starts at HOME (`HOME_STEPS` in `sim/config.py` = HOME in the controller script); fewer elbow steps lifts the boom; elbow and wrist turn 1:1 with their servos. the CAD has no link lengths, so `BOOM_LEN`, `WRIST_LEN`, `HAND_LEN` and the home angles were fitted so HOME reaches the floor with the jaws down, TO_UNCAPPER lands over the funnel, TO_BASKET over the tray and LIFT_DEPOSIT (B) 26 cm forward, past the bumper; the boom pivot sits 25 mm ahead of the turntable axis (`PIVOT_FORWARD`). the uncapper and basket are placed where TO_UNCAPPER and TO_BASKET put the gripper.
- **wheels**: 4" direct drive (`WHEEL_DIAMETER`), 15 kg.
- **cups**: lids cant be removed yet (no mechanism on the robot), so cups always score as unseparated.

### c. bench servo tool (servo_json_bridge + arm_control.py)
for testing servos and teaching poses without the robot running. the esp32 can be the robot board itself (same BusLinker pins) or a spare one.
1. flash `servo_json_bridge` to the esp32 wired to the BusLinker.
2. set `SERIAL_PORT` at the top of `src/arm_control.py` to that esp32's COM port, and check `ARM_IDS` matches the servos plugged in.
3. run it
    ```powershell
    .venv\Scripts\activate
    py src/arm_control.py
    ```
4. on startup it reads the offsets, makes sure no servo is stuck in velocity mode, saves `ARM_LIMITS` into any servo that doesnt have them yet, reads the startup position, then prints the keys. type a key + enter.

#### teleop (t): how you make every pose
**this is the main way to get pose numbers!!**
1. press `t` + enter. every servo in `ARM_IDS` goes limp (torque off), so **hold the arm** or it drops.
2. move the arm by hand to where you want it. the positions print every 0.5 s (`TELEOP_INTERVAL`), in `ARM_IDS` order:
    ```
      pos: [1012, 1412, 1178, 3300, 575, 0]
    ```
3. when its where you want it, copy that last `pos:` line.
4. press enter: torque back on, the arm holds right there.
5. paste the numbers into a pose (see [poses](#poses)), restart the script and test it on a key. go slow the first time (low speed).

- `None` in the printout = that servo didnt reply.
- k + enter while in teleop = the servo's built in calibration (current pose becomes ~2048, saved in the servo, asks y first). you normally dont need this.

#### everyday keys
| key | does |
|---|---|
| your `KEYS` (w, s, p, ar, acr, o = HOME right now) | run that pose / sequence |
| **t** | **teleop: torque off, move the arm by hand, positions print. enter = hold again** (see above) |
| r | read positions once |
| x | go back to the startup position |
| gc | close the gripper until it grips (prints load + position each reading) |
| go | open the gripper |
| g / h (or uc / uac) | spin the uncapper: g lets go, h unscrews. prints its load, enter = stop |
| c | **pressed (no Enter) while any sequence runs**: stops it (and the unscrew) and opens the gripper. at the prompt: `UNCAP_BOTTLE` only if the last gripper command was a grip (after a let-go: `gc`, then `c`), else just opens. `UNCAP_BOTTLE` (run after w): opens to `UNCAP_DROP_TRAVEL` (0 = `GRIP_OPEN`, 1 = `GRIP_CLOSED`) to drop it in, `TO_UNCAPPER_2`, regrip, `UNSCREW_CAP`, `AWAY_FROM_UNCAPPER` (the robot's version now seats first and checks the regrip: see UNSCREW_CAP below) |
| v | velocity jog `JOG_SERVOS` with i j k l, space = stop, enter / esc = leave |
| f | position jog `JOG_SERVOS` to the ends of `POS_JOG_ENDS`, same keys |
| **m** | **[manual mode](#manual-mode)**, hold a key to move: arrows = shoulder / elbow (left stick), W A S D = wrist down / rotate (right stick), Q / E = gripper open / close, F = open fully, G = grip, `,` / `.` = nudge, space = freeze everything (let go of all keys to go on), esc = leave. the keys only count while the terminal is the active window |
| d | dump registers 0-70 of every servo (read only), saved to `src/reg_dump.json` |
| l | show angle limits and offsets (read only) |
| q | quit |

#### keys that save into the servos (asks y to confirm)
these write the servo's memory, so **they stay after power off**.
| key | does |
|---|---|
| a | set the angle limits until power off (backs up the old ones to `limits_backup.json` first) |
| A | set and **save** the angle limits |
| b | write the backed up limits back (permanent) |
| z | zero offsets: the current pose reads `ZERO_TARGET` |
| u | set every offset back to 0 (raw positions) |
| k | servo's built in calibration: current pose becomes ~2048, turn count cleared |

### d. board_test and servo_set_id
**board_test**: checks the robot board's soldered connections with the real devices plugged in. flash env `board_test` to the robot esp32, open the serial monitor at 115200 and read the `RESULT:` line every ~2 s. wiggle wires / press on joints while it runs, a bad joint shows up as a test flipping to FAIL. it checks idle levels, I2C (navX whoami + yaw), BusLinker (finds servo IDs, position, voltage), CAN loopback (only the transceiver needs power) and CAN with the odrives (heartbeats + ACK). flash `robot_slave` again after.

**servo_set_id**: gives a new HX-30HM servo its ID. **only one servo on the bus.** set `CURRENT_ID` and `NEW_ID` at the top of `src/servo_set_id/servo_set_id.cpp`, flash env `servo_set_id`, open the serial monitor at 115200 and look for `PASS: servo answers at the new ID only`. it uses the robot board's BusLinker pins (14 / 27), so flash it straight onto the robot esp32. flash `robot_slave` (or `servo_json_bridge`) again after.

### e. odrive setup (odrive_setup.py)
all four odrives' settings live in `src/odrive_settings.py`: `ODRIVE_CONFIG` is the odrive GUI's config export pasted as is, `NODE_CONFIG` adds lines for one odrive (spinout thresholds). the driving script reads its threshold lines from the same file.

plug one odrive or all four into the pc over USB (it uses every one plugged in; `--count N` waits for exactly N), **lift the wheels and keep the robot esp32 off**, then from `src/`:

| command | does |
|---|---|
| `python odrive_setup.py` | writes the config, saves, calibrates all four at once (motor + encoder offset), saves, report |
| `python odrive_setup.py --nodes 3` | only BLodrv3 |
| `python odrive_setup.py --no-calibrate` | config + save only, e.g. after changing a spinout threshold |
| `python odrive_setup.py --calibrate-only` | calibrate + save only |
| `python odrive_setup.py --report` | changes nothing |

only values that differ are written, and an odrive is only saved (rebooted) when something changed. the report shows per odrive the measured phase resistance / inductance (one motor far off the others = wiring or that motor), spinout thresholds and current limits, prints the thresholds in `NODE_CONFIG` format to paste, backs up every full config to `src/odrive_configs/` and lists every setting that differs between the odrives. odrives not plugged in are compared from their newest backup there (marked `saved <date>`), so doing them one at a time still compares all four. a new or erased odrive: put its serial (printed as `found node ...`) in `NODE_BY_SERIAL` to give it its node id.

## editing the arm
the arm is set up at the top of `src/esp32_controller_armSeqTest.py` (robot) and `src/arm_control.py` (bench). both use the same ID order, so poses copy across unchanged:
```
ARM_IDS = [GRIPPER_ID, ELBOW_ID, SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID]
```
**restart the script after any edit**, it only reads them at startup. both scripts check every pose and sequence at startup and stop with a message if something is off (short list, position outside the limits, acc out of range...).

### poses
a pose is where each servo should go, and how fast. get the numbers with [teleop](#-teleop-t-how-you-make-every-pose).
```python
#                gripper elbow shoulder wrist_rot wrist_down uncapper
LIFT = pose([None,   2400,  None,    None,     830,       None],
            speed=[0, 6000,  1500,    0,        300,       0],
            acc=200)
```
- **positions** (first list): one per servo, in `ARM_IDS` order. paste the teleop `pos:` line here.
    - `None` = dont touch that servo, it stays wherever it is. use it for every servo the pose doesnt care about, so the pose can run from anywhere (eg. LIFT only moves the elbow and wrist_down).
    - 4096 steps = one full turn, 2048 = half a turn. multi turn servos can go past 4095 or below 0 (inside their limits).
    - keep the uncapper `None` unless the pose is about the uncapper.
    - `by(amount)` = **where that servo is right now + amount**, read just before the move. handy for small nudges:
        ```python
        NUDGE_UP = pose([None, by(200), None, None, by(-150), None])   # elbow 200 further, wrist_down 150 back
        ```
        in `arm_control.py` a result outside the servo's limits is skipped (with a message). on the robot the servo's own limits clamp it.
- **speed**: steps/s per servo, same order. one number = the same for all. leave it out = `ARM_SPEED` (controller) / `SPEED` (arm_control). max 3400, more is clamped (the script warns you). the speed of a `None` servo doesnt matter.
- **acc**: how hard it speeds up, 0..254, one number or a list. leave it out = `ARM_ACC` / `ACC`.
- the comment row above the pose (`# gripper elbow ...`) is worth copying, it saves counting commas.
- the same pose works in both scripts, paste it into both `esp32_controller_armSeqTest.py` and `arm_control.py`.
- lists can be longer than `ARM_IDS` (extras are ignored, handy on the bench with fewer servos) but never shorter, the script stops at startup.

### sequences and the rest
- **sequence**: a list of poses, waits (a number = seconds) and other sequences.
    ```python
    PUT_DOWN = [REVERSE_SHOULDER, 1.0, REVERSE_LIFT, HOME]
    PICK_AND_PLACE = [PICK_UP, 1.0, PUT_DOWN]
    ```
- **Start-relative servos** (`START_RELATIVE`, both scripts): only the wrist_rotate (it skips, so its absolute reading isn't trusted). Its position when the script starts counts as `WRIST_ROTATE_HOME` (0): **start with the wrist in the `ROTATE_GRIPPER_1` orientation**. A target X goes to startup + (X − that value); by() stays current + amount. The gripper and wrist_down use their own absolute readings. On the robot each script start sends a new `startToken` and robot_slave reads those servos then; on the bench, calibrating (k / z / u) keeps the start where it was.
- **GRIP_UNTIL_HELD** (`arm_control.py`; the controller script uses `GRIP_THEN_CHECK`): in a sequence, closes until it grips and only then goes on. if it grips nothing the rest of the sequence is skipped. poses after it should leave the gripper `None`, or they end the squeeze. a grip that stops within `GRIP_EMPTY_MARGIN` of `GRIP_CLOSED` (jaws met) counts as nothing gripped.
- **GRIP_THEN_CHECK** + **if_grip_between(lo, hi, then, otherwise)** (robot controller): the grip waits for its result but never skips; the branch runs `then` only if it gripped and stopped between lo and hi. **give_up(why)** logs a warning and skips the rest.
- **if_slim(slim=..., otherwise=...)**: picks a branch from where the gripper stopped on its last grip. past `SLIM_BLOCK_POS` = slim wooden block. either branch can be a pose, a sequence or `[]`.
    ```python
    PICK_UP = [LIFT, 0.5, if_slim(slim=[], otherwise=TO_UNCAPPER)]   # slim block: just lift it
    ```
    every grip prints / plots where it stopped: set `SLIM_BLOCK_POS` between the stop on a normal block and the stop on a slim one.
- **if_last_pose(POSE, then=..., otherwise=...)** (controller script): picks from the last arm pose sent (POSE can be a list: any of them). works in a sequence or straight on a button (it decides when you press it). eg. the left bumper and B:
    ```python
    UNCAP_OR_OPEN = if_last_pose(TO_UNCAPPER_2, then=UNCAP_BOTTLE,
                                 otherwise=if_last_pose(LIFT_DEPOSIT, then=OPEN_AND_FLICK,
                                                        otherwise=OPEN))
    DEPOSIT = if_last_pose([TO_UNCAPPER, TO_UNCAPPER_2, AWAY_FROM_UNCAPPER], then=GO_DEPOSIT_FROM_UNCAPPER,
                           otherwise=LIFT_DEPOSIT)
    ```
    branches nest, so `then` / `otherwise` can be another `if_...`.
- **stall watch**: `STALL_LOAD`, `STALL_TIME`, `STALL_PROGRESS` (both scripts). while a servo moves to its pose it gets checked: no `STALL_PROGRESS` steps closer in `STALL_TIME` with `|load| >= STALL_LOAD` = **torque cut** on that servo until its next pose. gripping (GRIP / gc) is not watched. `STALL_TIME = 0` turns it off. needs `robot_slave` / `servo_json_bridge` flashed from this commit.
- **gripper tuning**: `GRIP_OPEN`, `GRIP_CLOSED`, `GRIP_LOAD` (below the load once the gripper has stopped on an object; a grip needs that load with the jaws stopped for `GRIP_LOAD_TIME`), `GRIP_HOLD_MAX`, `GRIP_TIMEOUT`.
- **buttons**: `BUTTON_MACROS` (controller script) maps buttons / triggers to a pose, sequence, GRIP or OPEN. `KEYS` (arm_control.py) maps typed keys. e-stop, zero yaw, clear errors and drive mode buttons are reserved.
- **angle limits** (registers 9-12, multi turn = `-30719..30719`, about 7.5 turns each way. `(0, 0)` = the servo wont move at all):
    - controller script: `SERVO_LIMITS = {ELBOW_ID: (-30719, 30719)}` only writes the servos listed. the robot reads each one and saves only if they differ. servos left out keep what they have. `ARM_LIMITS` is only used to check poses.
    - arm_control.py: `ARM_LIMITS` is saved into every servo at startup, `SERVO_LIMITS` overrides it per servo (servo 15, the HX-65HM, only does one turn).
- **UNSCREW_CAP** (on the robot: left bumper right after left trigger runs `UNCAP_BOTTLE = [TO_UNCAPPER_2, ARRIVED, UNCAP_DROP, ARRIVED, UNCAP_DROP_WAIT, GRIP_THEN_CHECK, unscrew_if_on_bottle()]`: seats the bottle in the funnel still holding, opens to `UNCAP_DROP_TRAVEL` of the way from `GRIP_OPEN` to `GRIP_CLOSED` (if the gripper doesn't get there, all the way instead), regrips, and unscrews only if the regrip stopped inside `BOTTLE_GRIP`. otherwise it opens, goes back up to `TO_UNCAPPER`, down to `TO_UNCAPPER_2` and regrips, up to `REGRIP_TRIES` times, then gives up with a warning. on the bench: c):
    - the uncapper unscrews (h's way). once it has turned `MIN_CAP_TURNS`, every `PROBE_EVERY` the wrist tries to lift a bit, slowly.
    - wrist load hits `PROBE_LOAD` = cap still on: back down, try again.
    - moved `LID_FREE_STEPS` with the load still low = lid off: uncapper turns `RELEASE_TURNS` g's way (lets go of the cap), wrist goes up `LID_OFF_LIFT`, then pushes the bottle down `PUSH_DOWN` from there (forces the lid down the chute), then `AWAY_FROM_UNCAPPER`. the `CAP_TURNS` fallback lets go and pushes down the same way.
    - uncapper load over `UNCAPPER_STALL_LOAD` for `UNCAPPER_STALL_TIME` (jammed), or `CAP_TIMEOUT`: it stops and **keeps hold** of the cap and bottle, and the sequence goes on to `AWAY_FROM_UNCAPPER` ("LID STILL ON" warning).
    - on the robot it runs on the robot itself (reads the wrist every ~15 ms). the numbers are at the top of the controller script, sent with each uncap: change them and restart the script, no reflash.
    - on the bench every try is printed (load, how far it moved): tune the numbers there, then copy them to the controller. enter stops it.
    - if that's too fiddly, `CAP_DETECT = False`: it just spins `CAP_TURNS` turns, then lets go.
- **branches for buttons** (controller script): `if_last_pose(pose or [poses], then, otherwise)` picks by the last arm pose sent, `alternate(first, second)` swaps each press. they nest, eg. `DEPOSIT`.
- **ARRIVED** (controller script): in a sequence, waits until the last pose has actually got there (the robot reports it). if a servo stalls or stops short the rest of the sequence is skipped, and after `ARRIVE_TIMEOUT` it gives up.
- **spinning a servo** (controller script, velocity mode):
    - `spin(SERVO_ID, speed)`: turns nonstop at speed (steps/s, minus = the other way) until `stop_spin(SERVO_ID)`. it runs next to the arm, so the sequence goes straight on.
    - `spin_until_next_press(SERVO_ID, speed)`: same, but your next button / trigger press stops it (and that press still runs its own macro). the e-stop stops it too.
    the dpad uncapper tests use it. on the bench, h unscrews and g lets go (minus / plus here).
- **speed** is clamped to -3400..3400 by the servo library, the script warns if a pose asks for more. **acc** is 0..254.

## hardware setup
### pinout (robot esp32)
| connection | esp32 pins | notes |
|---|---|---|
| BusLinker (arm servos) | RX 14 <- BusLinker TX, TX 27 -> BusLinker RX | 1 Mbaud. not GPIO12, its a strapping pin and the board boot loops |
| CAN transceiver (odrives) | TX 25 -> CTX, RX 26 <- CRX | 250 kbit/s, odrive node IDs 1-4 |
| navX2 imu (I2C) | SDA 22, SCL 23 | 100 kHz, address 0x32 |

GPIO 34-39 are input only, so they cant be TX, SDA or SCL. `servo_json_bridge` uses the same BusLinker pins.

> ⚠️ **I2C needs 4.7k pull-ups** from SDA and SCL to 3.3 V. the esp32's internal ~45k are too weak and the imu drops out.

> ⚠️ **CAN needs exactly two 120 Ω terminators**, one at each end of the bus. remove any extra (e.g. one on the transceiver board if its not at an end).

### parts
1. Motor -> [D5065 270KV](https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html#d5065-270kv)
    - ![alt text](documentationMaterial\D5065_specs.png)
    - estimate loadless rpm @ 14.8v = 3996rpm / 66 turns/s (:skull:)  
    - target rpm = 800rpm / 13turns/s
2. Driver -> Odrive S1
3. Battery -> [Elements 6200mAh 100C 14.8V Lipo](https://hobbysquare.com.sg/collections/battery-4s-14-8v/products/elements-6200mah-100c-14-8v-lipo-battery-for-rc-car-hardcase) 
    - estimate continuous current draw = ~300A
### wiring
!todo

setting up motor wires  
1. trim to a clean slate
2. if you trim quite short, and see strands of copper wire instead of a hemogenous block with solder, continue to step 3, else skip to step 4.
3. remove the enamel from the copper strands. you can either do this by sanding the wire until the enamel is gone, or the [solder pot method](https://www.youtube.com/watch?v=pByM6vsicaE). if you dont do this, you will face unbalanced phase resistances.
4. [crimp a ferrule](https://www.youtube.com/watch?v=cqyYBua4pX4&t=99s) (or dont, but i like ferrures because youll never get stray wires sticking out the side, and i personally and unscientifically think the mechanical connection is stronger and its less likely to fall out)
5. stick the boi into the a,b,c screw terminals
6. the exact wire that you stick into each terminal doesnt matter. however, if the motor is spinning the wrong way (ie. forward is backwards) swap any 2 wires


### motor config
1. use the odrive [gui](https://gui.odriverobotics.com/configuration) (which is just a nicer version of odrivetool, which can also be found in the venv, `.venv`)
2. in the power source tab
    - DC bus overvoltage level = 18v (what is the maximum voltage our battery should be at)
    - DC bus undervoltage level = 12v (what is the minimum voltage our battery should be at)
    - DC max positive current = 100A (theroedically, could be like 6.2Ah * 100C = 620A, x50% for margin, 300A. but yknow be safe)
    - DC max negative current = -5A (again, therodeically, charge rate of the battery is 1-3C, max 5C, so could be like 6.2Ah*5C = 18.6A, x50% for margin, -9A. but again yknowbesafe)  
3. in the motor tab
    - choose d5065
    - motor calib current = 20A
    - motor calib voltage = 1.5v
    - lock-in spin current = 33A
    - (for more infomation on calibration params read [this](https://docs.odriverobotics.com/v/latest/articles/motor-parameters.html#motor-parameters-troubleshooting))
    - use thermistor enabled
4. in encoder tab 
    - choose amt21xB-V-OD
5. in control mode tab
    - soft velocity limit = 40 turns / s
    - hard velocity limit = 50 turns / s (about 3000rpm so)
    - tbh once we move to the drivetrain **these values should change**
6. in interfaces
    - turn on watchdog timer (default is 1s but when moving to drivetrain maybe drop it to 0.5s?)
    - turn on CAN
        - Ensure that baud rate is set to 250000
    - for now, keep to default, but when implementing can frfr, here are some pointers,
    - node id identifies the different motors in the bus. you can assign the id dynamically by matching id to serial number (each motor has a unchanging serial number) thorugh can interface, or just statically assign through the gui. bothwork, read [this](https://docs.odriverobotics.com/v/latest/manual/can-protocol.html#discovery-addressing) for more info
    - definately turn on heartbeat, incase the wire dies for whatever reason we can atleast detect it
    - consider turning on error cyclic messages
7. in apply and calibrate, 
    - click all the buttons sequentially.
    - if you only edited limits or stuff like that, if it says "takes effect: immediately" in the docs for that property, you only need to press "apply new configuration" button
    - if you get phase unbalanced, its time to fix the wires baby (read hardware setup section)
8. all dones
9. if for some reason we ever do it with a python script instead, here the params: 
    ```python
    odrv = odrv0
    odrv.config.dc_bus_overvoltage_trip_level = 18
    odrv.config.dc_bus_undervoltage_trip_level = 12
    odrv.config.dc_max_positive_current = 90
    odrv.config.dc_max_negative_current = -1
    odrv.config.brake_resistor0.enable = False
    odrv.axis0.config.motor.motor_type = MotorType.PMSM_CURRENT_CONTROL
    odrv.axis0.config.motor.pole_pairs = 7
    odrv.axis0.config.motor.torque_constant = 0.030629629629629628
    odrv.axis0.config.motor.current_soft_max = 65
    odrv.axis0.config.motor.current_hard_max = 85
    odrv.axis0.config.motor.calibration_current = 20
    odrv.axis0.config.motor.resistance_calib_max_voltage = 1.5
    odrv.axis0.config.calibration_lockin.current = 33
    odrv.axis0.motor.motor_thermistor.config.enabled = True
    odrv.axis0.motor.motor_thermistor.config.r_ref = 10000
    odrv.axis0.motor.motor_thermistor.config.beta = 3435
    odrv.axis0.motor.motor_thermistor.config.temp_limit_lower = 110
    odrv.axis0.motor.motor_thermistor.config.temp_limit_upper = 130
    odrv.axis0.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
    odrv.axis0.controller.config.input_mode = InputMode.VEL_RAMP
    odrv.axis0.controller.config.vel_limit = 10
    odrv.axis0.controller.config.vel_limit_tolerance = 1.2
    odrv.axis0.config.torque_soft_min = -math.inf
    odrv.axis0.config.torque_soft_max = math.inf
    odrv.axis0.trap_traj.config.accel_limit = 10
    odrv.axis0.controller.config.vel_ramp_rate = 10
    odrv.can.config.protocol = Protocol.SIMPLE
    odrv.can.config.baud_rate = 0
    odrv.axis0.config.can.node_id = 63
    odrv.axis0.config.can.heartbeat_msg_rate_ms = 100
    odrv.axis0.config.can.encoder_msg_rate_ms = 10
    odrv.axis0.config.can.iq_msg_rate_ms = 10
    odrv.axis0.config.can.torques_msg_rate_ms = 10
    odrv.axis0.config.can.error_msg_rate_ms = 100
    odrv.axis0.config.can.temperature_msg_rate_ms = 1000
    odrv.axis0.config.can.bus_voltage_msg_rate_ms = 1000
    odrv.axis0.config.enable_watchdog = True
    odrv.axis0.config.watchdog_timeout = 1
    odrv.axis0.config.load_encoder = EncoderId.RS485_ENCODER0
    odrv.axis0.config.commutation_encoder = EncoderId.RS485_ENCODER0
    odrv.rs485_encoder_group0.config.mode = Rs485EncoderMode.CUI_AMT21_EVENT_DRIVEN
    odrv.config.enable_uart_a = True
    odrv.config.gpio7_mode = GpioMode.UART_A
    odrv.config.gpio6_mode = GpioMode.UART_A
    odrv.config.uart_a_baudrate = 115200
    ```

## more docs
- [SETUP.md](SETUP.md): install, build, COM ports, flashing, troubleshooting
- [espnow-messaging.md](documentationMaterial/espnow-messaging.md): the binary packet format between pc, pc_master and robot
- [hx30hm-position-direction.md](documentationMaterial/hx30hm-position-direction.md), [hx30hm-position-mode-fix.md](documentationMaterial/hx30hm-position-mode-fix.md), [hx30hm-speed-limits.md](documentationMaterial/hx30hm-speed-limits.md): HX-30HM servo notes
- [hx65hm-angle-limits.md](documentationMaterial/hx65hm-angle-limits.md): why servo 15 (HX-65HM) only does one turn
- [porting-to-pioarduino.md](documentationMaterial/porting-to-pioarduino.md): moving an arduino IDE sketch into this project
