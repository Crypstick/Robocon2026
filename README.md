# Robocon2026

## hardware setup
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


## software setup
### pc (python)
pc side python scripts live in `pc/`. the pc side python script is unfortunately **windows only** (blame kevin why he use xinput)  
you have to build the virtual enviroment before launching scripts to make sure you have all the dependences (odrive, pyserial, [XInput-Python](https://github.com/Zuzu-Typ/XInput-Python/tree/master))
1. launch terminal in this ```Robocon2026``` folder
2. type the following
    ```powershell
    py -m venv .venv
    .venv\Scripts\activate
    py -m pip install -r requirements.txt
    ```

3. run the controller (with `pc_master` firmware on the esp32 plugged into the pc)
    ```powershell
    py pc/esp32_controller_armSeqTest.py
    ```
    check the binary protocol anytime with `py pc/protocol.py --selftest`

### firmware (pioarduino)
all esp32 code is one pioarduino project: `platformio.ini` at the repo root, with one env per board.

| env | folder | flashed to |
|---|---|---|
| `pc_master` | `firmware/pc_master/` | the esp32 wired to the pc (ESP-NOW <-> serial relay) |
| `robot_slave` | `firmware/robot_slave/` | the esp32 on the robot |
| `servo_set_id` | `firmware/servo_set_id/` | the robot board, only when setting a new HX-30HM servo id. re-flash `robot_slave` after |

shared code: `lib/protocol/protocol.h` (one copy, used by both firmwares, mirrored by `pc/protocol.py`), `lib/HX_30HM/`, `lib/navX/`. ODriveArduino v0.10.9 is downloaded automatically. you do **not** need anything in `Documents\Arduino\libraries`.
the platform is pinned to pioarduino `55.03.312-1` = arduino-esp32 core **3.3.12**. change it in one place (`[env]` in `platformio.ini`) and test on the robot before committing.

first time setup
1. in vscode, install the **pioarduino IDE** extension (`pioarduino.pioarduino-ide`). vscode suggests it when you open this folder.
2. if you have the official **PlatformIO IDE** extension, **uninstall it**. the two fight over the same commands and the same `~/.platformio` folder.
3. open the `Robocon2026` folder. the first build downloads the platform and toolchain (a few minutes).
4. copy `platformio_override.example.ini` to `platformio_override.ini` and set your COM ports. the file explains how to find them. it is gitignored because everyone's COM numbers are different.

building / uploading
1. pick the env in the vscode status bar (bottom, `env:...`)
2. click build (check mark) or upload (arrow). serial monitor (plug) opens at 115200 with crash backtraces decoded.
3. or from the pioarduino terminal: `pio run -e robot_slave -t upload`, `pio device monitor -e robot_slave`

notes
- `pc_master` talks binary to the pc, so its serial monitor shows garbage. that is expected; the python script is its monitor.
- old arduino IDE sketches (json protocol pair, servo prototype) are in `legacy/`. they are not built by pioarduino.
