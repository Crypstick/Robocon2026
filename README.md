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
| `sim/` | mujoco driving simulator, see [simulator](#b-simulator) |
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
| left trigger | `PICK_UP` (lift, then to the uncapper, unless its a slim block: then it just lifts) |
| right trigger | `PUT_DOWN` |
| A | `PICK_BASKET` (lift and swing over the basket) |
| B | `PUT_INTO_BOX` |
| right bumper | `GRIP` (close until it grips, then keep squeezing) |
| left bumper | `OPEN` gripper |
| dpad down | **arm e-stop**: stops every macro, servos freeze where they are |
| dpad up | clear the e-stop (nothing on the arm works until you do) |
| back (view, left) | zero the yaw. do it facing away from you, then stick up = away from the driver |
| start (menu, right) | clear odrive errors |
| Y | toggle field oriented <-> robot relative (stick up = arm side) |

- one press or one trigger tap runs the whole macro, you dont have to hold it.
- gripper macros (GRIP / OPEN) run at the same time as arm macros. a new press replaces whatever that lane was doing.
- the macros are set in `BUTTON_MACROS` in the script, see [editing the arm](#editing-the-arm).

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
| `NO TELEMETRY from the robot for 1 s` | robot reset, froze, or out of radio range |
| `ROBOT REBOOTED: ...` | robot esp32 restarted, with the reason |
| `robot telemetry is N B, this script expects M B` | robot firmware is from another commit: flash `robot_slave` again |
| `gripper: GRIPPED (load 640, stopped at 2300)` | grip result. the stop position is what `SLIM_BLOCK_POS` compares |
| `[master] ...` | messages from `pc_master` itself |

#### rerun plots
everything is logged under `robot/`:
- `robot/motors/*` wheel speeds, `robot/errors/*` and `robot/states/*` per odrive
- `robot/heading/target`, `yaw`, `correction` (heading lock)
- `robot/can/*` bus state, error counters, `odrv_silent`
- `robot/grip/load`, `state`, `pos` (use these to tune `GRIP_LOAD` and `SLIM_BLOCK_POS`)
- `robot/arm/missing`, `robot/imu/i2c_err`, `robot/cmd` (stick input)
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
| F9 | new match (new random drop) |
| F10 | retry: robot back to its start area, clock keeps running (rule 4-6-1) |
| F11 | pause (practice only) |
| `[` / `]` | cameras: operator (default) / top / chase / arm close-up |
| Esc | free mouse camera |

controller works the same as on the robot ([controls](#controls)). you start in your team's start area (`MY_TEAM` in `sim/config.py`: blue = area 2, top right on the drawing) and watch from your operator area, at the `OPERATOR_EDGE` side of that corner. the robot starts facing away from you, so zero the yaw (back) straight away, like at the competition. the top camera shows the field the same way up as the drawing.

#### what is simulated
- drive: the x-drive mixing, field oriented drive and PD heading lock, ported from `robot_slave.cpp` (`slave.py`). wheels ramped at 15 turns/s² (`WHEEL_RAMP`; the odrive config below says 10).
- arm: joints follow your poses and speeds. the gripper hangs straight down at HOME (`HAND_PITCH`, `HAND_LEN`), so flat wooden blocks are gripped from above; wrist_rotate turns it about that vertical axis. gripping is simplified: close (GRIP) with an item between the jaws and it snaps on. the jaws stop at its width, so `if_slim` still finds the slim block.
- uncapper: releasing a 500 ml bottle at the funnel (TO_UNCAPPER + OPEN) clamps it there, cap down. after servo 22 turns 1.5 turns, or 1.5 s, the cap drops into the basket. GRIP at the funnel takes the bottle back out.
- basket: PICK_BASKET (LIFT then ROTATE_TO_BASKET) swings the gripper over it. OPEN there drops the item into the free slot nearest the jaws (2 x 2 per layer, `BASKET_GRID`); GRIP there takes the item in the slot nearest the jaws.
- field (appendix 1): 5400 square. combustible bins along the top side, plastic on the right, lithium-ion batteries at the bottom, recyclable on the left. each side has 4 team bins (250 wide, 380 deep, 204 tall, team number shown as dots) in the drawing's order, with closed 320 gaps between them and a 12 mm sorting plate in front. the rest of the 400 edge band is the hatched slope, rising to 200 mm at the edge, and the robot stops against it. there are four 600 start areas and the 1200 waste scattering area; items drop inside its 1000 frame.
- scoring (rule 4-5): +1 correct, -2 wrong, -5 battery wrong, -2 unseparated (capped bottle, cup with its lid), set multiplier (n+1), -10 once for dumping, -5 false start. results go to `sim/results.csv`.

#### guesses to correct in `sim/config.py`
- **arm geometry**: positions come from Robot V2 in fusion: turntable at the chassis centre, uncapper 140 mm to its right, storage tray 146 mm behind, turntable at 1/4 of the shoulder servo, HOME 30° right of straight ahead. the CAD has no link lengths, so `BOOM_LEN`, `WRIST_LEN`, `HAND_LEN` and the home angles were fitted so HOME reaches the floor, LIFT + ROTATE_TO_BASKET lands over the tray and TO_UNCAPPER over the funnel.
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
| your `KEYS` (w, s, p, ar, acr, h right now) | run that pose / sequence |
| **t** | **teleop: torque off, move the arm by hand, positions print. enter = hold again** (see above) |
| r | read positions once |
| x | go back to the startup position |
| gc | close the gripper until it grips (prints load + position each reading) |
| go | open the gripper |
| uc / uac | spin the uncapper clockwise / anticlockwise, enter = stop |
| g | velocity jog `JOG_SERVOS` with i j k l, space = stop, enter / esc = leave |
| f | position jog `JOG_SERVOS` to the ends of `POS_JOG_ENDS`, same keys |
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
- **GRIP_UNTIL_HELD**: in a sequence, closes until it grips and only then goes on. if it grips nothing the rest of the sequence is skipped. poses after it should leave the gripper `None`, or they end the squeeze.
- **if_slim(slim=..., otherwise=...)**: picks a branch from where the gripper stopped on its last grip. past `SLIM_BLOCK_POS` = slim wooden block. either branch can be a pose, a sequence or `[]`.
    ```python
    PICK_UP = [LIFT, 0.5, if_slim(slim=[], otherwise=TO_UNCAPPER)]   # slim block: just lift it
    ```
    every grip prints / plots where it stopped: set `SLIM_BLOCK_POS` between the stop on a normal block and the stop on a slim one.
- **gripper tuning**: `GRIP_OPEN`, `GRIP_CLOSED`, `GRIP_LOAD` (close it on nothing and on an object once, pick between the two loads), `GRIP_HOLD_MAX`, `GRIP_TIMEOUT`.
- **buttons**: `BUTTON_MACROS` (controller script) maps buttons / triggers to a pose, sequence, GRIP or OPEN. `KEYS` (arm_control.py) maps typed keys. e-stop, zero yaw, clear errors and drive mode buttons are reserved.
- **angle limits** (registers 9-12, multi turn = `-30719..30719`, about 7.5 turns each way. `(0, 0)` = the servo wont move at all):
    - controller script: `SERVO_LIMITS = {ELBOW_ID: (-30719, 30719)}` only writes the servos listed. the robot reads each one and saves only if they differ. servos left out keep what they have. `ARM_LIMITS` is only used to check poses.
    - arm_control.py: `ARM_LIMITS` is saved into every servo at startup, `SERVO_LIMITS` overrides it per servo (servo 15, the HX-65HM, only does one turn).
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
