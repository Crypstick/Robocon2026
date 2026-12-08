# Setup from a fresh clone

How to go from `git clone` to flashing the robot on a new Windows machine. You need nothing from an old Arduino IDE install: every library is in the repo or downloaded by the build.

## 0. What you need

- Windows (the PC controller script uses XInput, so it only runs on Windows)
- [Git](https://git-scm.com/download/win)
- [VS Code](https://code.visualstudio.com/)
- Python 3.14 (only for the PC controller script; the firmware build brings its own Python)
- A USB cable for each ESP32 (ESP32 Dev Module boards)

## 1. Clone

```powershell
git clone https://github.com/Crypstick/Robocon2026.git
cd Robocon2026
```

## 2. Install pioarduino, not PlatformIO

1. In VS Code, open the Extensions panel and install **pioarduino IDE** (`pioarduino.pioarduino-ide`). VS Code also suggests it when you open this folder.
2. If the official **PlatformIO IDE** extension (`platformio.platformio-ide`) is installed, **uninstall it**. The two extensions use the same commands and the same `~/.platformio` folder and break each other. The stock PlatformIO platform also can't build this code (it ships Arduino core 2.x).
3. Restart VS Code. Close every VS Code window, not just this one.

## 3. Open the project and build once

1. **File → Open Folder →** `Robocon2026` (the folder with `platformio.ini` in it).
2. Wait for pioarduino to finish initialising (bottom-right notifications).
3. In the status bar at the bottom, click the env selector (`env:...`) and pick `robot_slave`.
4. Click **Build** (the ✓ in the status bar).

The first build downloads the pinned platform (pioarduino `55.03.313`, Arduino-ESP32 core **3.3.13**), the compiler, ESP-IDF tools and ODriveArduino. **It takes 5–15 minutes and is only slow once.** Later builds take seconds to a minute.

A successful build ends with `[SUCCESS]` and a RAM / Flash usage line. Warnings from `lib/HX_30HM/HX_30HM.cpp` about `NULL` are known and harmless.

## 4. Find your COM port

COM numbers are different on every PC. plug in the board and look in **Device Manager → Ports (COM & LPT)**, or run `pio device list` in the pioarduino terminal. unplug / replug to see which one it is.

- flashing: pioarduino finds the port by itself. with two boards plugged in, pick the port in the status bar (next to the env) or add `--upload-port COMx` to the command, otherwise it can flash the wrong one.
- python scripts: put the port in `SERIAL_PORT` at the top of `src/esp32_controller_armSeqTest.py` (the `pc_master` board) and `src/arm_control.py` (the `servo_json_bridge` board).

## 5. Flash the boards

There are five firmwares, one env each:

| env | flash it to | when |
|---|---|---|
| `pc_master` | the ESP32 plugged into the PC | always |
| `robot_slave` | the ESP32 on the robot | always |
| `servo_set_id` | the robot ESP32 | only to give a new HX-30HM servo its ID, then re-flash `robot_slave` |
| `servo_json_bridge` | an ESP32 wired to the servos on the bench (or the robot board) | servo testing with `py src/arm_control.py` (set `SERIAL_PORT` at the top of that script) |
| `board_test` | the robot ESP32 | checking solder joints / wiring, then re-flash `robot_slave` |

To flash: pick the env in the status bar, then click **Upload** (→).

> ⚠️ Always pick **one** env. "Upload all" flashes every env in a row, and `servo_set_id` lands on top of the robot firmware.

The serial monitor (🔌 in the status bar) opens at 115200 baud and decodes crash backtraces into file:line. On `pc_master` the monitor shows garbage: that board talks binary to the PC, and the Python script is its monitor.

Command-line equivalents (pioarduino terminal):

```powershell
pio run -e robot_slave              # build
pio run -e robot_slave -t upload    # build + flash
pio device monitor -e robot_slave   # serial monitor
```

## 6. PC controller (Python)

From the `Robocon2026` folder:

```powershell
py -m venv .venv
.venv\Scripts\activate
py -m pip install -r requirements.txt
py src/protocol.py --selftest                # should end with "protocol selftest: OK"
py src/esp32_controller_armSeqTest.py        # needs pc_master flashed and plugged in
```

## Where things are

```
platformio.ini                  build config: platform pin, board, envs
src/<env>/<env>.cpp             the five firmwares, one folder each
lib/protocol/protocol.h         binary protocol shared by both firmwares (mirror: src/protocol.py)
lib/HX_30HM/, lib/navX/         vendored libraries
src/*.py                        PC-side Python (pioarduino ignores it)
sim/                            mujoco simulator (see README)
legacy/                         old Arduino IDE sketches, not built
documentationMaterial/          protocol spec, servo notes, motor specs
```

## Troubleshooting

| Symptom | Fix |
|---|---|
| Two PlatformIO sidebars or toolbars, or commands acting oddly | The official PlatformIO IDE extension is still installed. Uninstall it and restart VS Code (step 2). |
| `ModuleNotFoundError: No module named 'platformio'` (or `urllib3`, …) | `~/.platformio/penv` was damaged by an interrupted update. Close all VS Code windows and reopen: pioarduino reinstalls it. If that fails, delete `C:\Users\<you>\.platformio\penv` and reopen VS Code. |
| `MSys/Mingw is not supported` | You ran `pio` from Git Bash. Use the pioarduino terminal in VS Code or plain PowerShell. |
| `IncompatiblePlatform ... depends on PlatformIO Core >=6.2.0` | Someone pinned an older pioarduino release in `platformio.ini`. Keep `55.03.313` or newer. |
| Upload: `Failed to connect` / `Wrong boot mode` | Hold the board's **BOOT** button while the upload starts. Check you picked that board's port (step 4). |
| Upload went to the wrong board | Two boards plugged in: pick the port in the status bar or use `--upload-port COMx` (step 4). |
| `could not open port COMx: Access is denied` | Something else has the port open: a serial monitor, the Python script, or the Arduino IDE. Close it. |
| Robot boot-loops with `invalid header: 0xffffffff` | A device is holding GPIO12 at boot. See the pin comments at the top of `src/robot_slave/robot_slave.cpp`. |

## Changing the core version

The platform is pinned in one place: `platform = ...` under `[env]` in `platformio.ini`. To upgrade, change that URL, build every env, **test on the robot**, and only then commit.

Porting another Arduino IDE sketch? See [documentationMaterial/porting-to-pioarduino.md](documentationMaterial/porting-to-pioarduino.md).
