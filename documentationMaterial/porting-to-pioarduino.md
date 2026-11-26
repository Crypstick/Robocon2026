# Porting an Arduino IDE sketch to pioarduino

How the Robocon2026 sketches were moved from the Arduino IDE to pioarduino (Nov 2026), and the recipe for porting another one. For setting up a fresh clone, see [SETUP.md](../SETUP.md).

## What changed, in one picture

```
before (Arduino IDE)                              after (pioarduino)
src/roboconPCMaster_bin/                          firmware/pc_master/pc_master.cpp
    roboconPCMaster_bin.ino  ──────────────────►
    protocol.h  ─┐                                lib/protocol/protocol.h   (one copy)
src/RoboconRobotSlave_armSeqTest/                 firmware/robot_slave/robot_slave.cpp
    RoboconRobotSlave_armSeqTest.ino  ─────────►
    protocol.h  ─┘ (identical duplicate, deleted)
src/debuggingServoSoftwares/servo_set_id.ino ──►  firmware/servo_set_id/servo_set_id.cpp
~/Arduino/servo_json_bridge/*.ino  ────────────►  firmware/servo_json_bridge/servo_json_bridge.cpp
~/Arduino/libraries/HX_30M/  ──────────────────►  lib/HX_30HM/      (copied, stray .ino dropped)
~/Arduino/libraries/navX_I2C/*.h  ─────────────►  lib/navX/         (only the 3 headers)
~/Arduino/libraries/ODriveArduino/  ───────────►  lib_deps: git tag v0.10.9 (identical to the local copy)
~/Arduino/libraries/ArduinoJson/ (7.4.3)  ─────►  lib_deps: bblanchon/ArduinoJson@7.4.3
src/*.py, ~/Arduino/servo_json_bridge/*.py  ───►  pc/
old JSON sketches, prototype  ─────────────────►  legacy/   (still .ino, not built)
Arduino IDE: ESP32 Dev Module, core 3.3.12  ───►  platformio.ini: board = esp32dev, pioarduino 55.03.313 (core 3.3.13)
```

## The decisions and why

| Decision | Why |
|---|---|
| **One project, one env per firmware** (not one project per firmware) | Same chip, core and protocol. The platform pin lives in one place, and `protocol.h` is shared through `lib/` automatically. |
| **Full switch to `.cpp`**, no dual Arduino IDE support | Two build systems means two sets of library versions and board settings that drift apart. |
| **Folder name = env name = file name** (`firmware/robot_slave/robot_slave.cpp`) | Three tabs called `main.cpp` are unreadable, and so is `main.cpp:412` in an error. |
| **Vendor libraries with no upstream** (`lib/`), **pin the ones that have one** (`lib_deps`) | A clone builds with exactly the tested code, and needs nothing from anyone's `Documents\Arduino\libraries`. |
| **Pin the platform URL** (not `platform = espressif32`) | Unpinned means stock PlatformIO (core 2.0.17), which can't build this code. A pin means everyone builds with the same core. |
| **COM ports in a gitignored `platformio_override.ini`** | COM numbers differ per PC. Committing them means endless "fix my port" commits. |
| **Pure renames committed first, edits after** | `git log --follow firmware/robot_slave/robot_slave.cpp` traces back through the `.ino` history. |

## How it was done, step by step

1. **Snapshot.** Commit everything as-is on `main` (`09db3d6`), so there's a known-good Arduino IDE version to go back to.
2. **Branch.** `git switch -c pioarduino-port`.
3. **Move with `git mv`, no edits**, and commit. Rename `.ino` to `.cpp` here. The duplicate `protocol.h` was confirmed byte-identical with `diff`, then one copy was moved to `lib/protocol/` and the other `git rm`'d.
4. **Find out where every `#include` comes from.** For each one that isn't from the core (`esp_now.h`, `WiFi.h`, `Wire.h`, `driver/twai.h` are core), find the folder in `~/Arduino/libraries` and decide:
   - has a real upstream (GitHub / registry) → `diff -r` the local copy against that exact tag. If identical, use `lib_deps`. If it differs, vendor it, because someone patched it.
   - no upstream (vendor zip, example sketch) → copy only the `.h`/`.cpp` into `lib/<Name>/`.
5. **Write `platformio.ini`.** Shared settings go in `[env]`, and each firmware gets `[env:name]` with `build_src_filter = +<name/>`.
6. **Make each `.cpp` valid C++** (see the recipe below).
7. **Fix paths** in comments, docs and Python that pointed at the old `src/...` locations. `pc/protocol.py --selftest` was changed to read the single `lib/protocol/protocol.h`.
8. **Build every env.** Then compare sizes with the Arduino IDE's "Sketch uses …" lines (see below).
9. **Hardware test**, then merge.

## Recipe: porting one more sketch

Example: a sketch `~/Arduino/my_tool/my_tool.ino` that uses `SomeLib`.

1. **Create the folder and copy the sketch** (use `git mv` instead if it's already in the repo):
   ```powershell
   mkdir firmware\my_tool
   copy $HOME\Arduino\my_tool\my_tool.ino firmware\my_tool\my_tool.cpp
   ```
   Extra `.h`/`.cpp` files from the sketch folder go into the same `firmware/my_tool/` folder. Files used by several firmwares go into `lib/<name>/`.

2. **Add `#include <Arduino.h>`** as the first include of the `.cpp`. The IDE added it invisibly.

3. **Add the env** to `platformio.ini`:
   ```ini
   ; one line on what this firmware is and which board it goes on
   [env:my_tool]
   build_src_filter = +<my_tool/>
   ```

4. **Libraries.** Libraries already in `lib/` (`HX_30HM`, `navX`, `protocol`) are found automatically. For anything else, find its version (`library.properties` in `~/Arduino/libraries/<lib>`), then:
   ```ini
   lib_deps =
       ${env.lib_deps}              ; keep the shared ones (ODriveArduino)
       owner/SomeLib@1.2.3          ; from https://registry.platformio.org, or a git URL with #tag
   ```
   Setting `lib_deps` in an env **replaces** the `[env]` one, so keep the `${env.lib_deps}` line.

5. **Build** (pick the env, click ✓). The usual errors:

   | Error | Cause | Fix |
   |---|---|---|
   | `'foo' was not declared in this scope` | the IDE generated prototypes for you; `.cpp` doesn't | add `void foo(...);` declarations near the top. `robot_slave.cpp` needed 12 of them. |
   | `SomeLib.h: No such file or directory` | library not declared | step 4 |
   | `multiple definition of 'setup'` | an env is compiling more than one firmware folder | check that env's `build_src_filter` |
   | something compiled in the IDE but not here | different core version or board setting | compare core versions first |

6. **Add the env** to the tables in `SETUP.md` and `README.md`, and an entry to `platformio_override.example.ini`.

7. **Compare sizes** with the Arduino IDE build of the same sketch (see below), then test on hardware.

## Checking the port: sizes

For the same code, core and board settings, the IDE and pioarduino should produce nearly the same size. Measured at the port:

| | Arduino IDE (core 3.3.12) | pioarduino (core 3.3.13) | difference |
|---|---|---|---|
| `pc_master` flash | 887,776 | 918,133 | +30,357 (+3.4%) |
| `pc_master` RAM | 46,112 | 46,576 | +464 (+1.0%) |
| `robot_slave` flash | 936,476 | 975,481 | +39,005 (+4.2%) |
| `robot_slave` RAM | 48,744 | 49,208 | +464 (+1.0%) |

The same +464 B of RAM in two very different programs points to a difference in the framework, not in our code: core 3.3.13 vs 3.3.12, plus pioarduino's default build flags. A jump of tens of percent, or a difference that only shows up in one firmware, would mean a setting or library differs.

## Gotchas hit during the port

- **The official PlatformIO extension and pioarduino can't both be installed.** They share `~/.platformio` and broke each other's Python environment. Keep only pioarduino.
- **pioarduino `55.03.312-1` (core 3.3.12) rejects PlatformIO Core `6.2.0.post1`** because of a version-check bug. `55.03.313` fixed it, which is why we're on core 3.3.13.
- **Don't run `pio` from Git Bash.** ESP-IDF's tool installer refuses MSYS ("MSys/Mingw is not supported"), and a failed install can leave `~/.platformio/penv` half-broken. Use the VS Code pioarduino terminal or PowerShell.
- **`servo_json_bridge` uses GPIO12 for servo RX** (`#define RXD1 12`). GPIO12 is a strapping pin, and the BusLinker idling high on it at reset is what caused the robot's `invalid header: 0xffffffff` boot loop (see `robot_slave.cpp`, which moved to GPIO14). That's fine on a bench board as long as it boots, but if it boot-loops, that's why.
