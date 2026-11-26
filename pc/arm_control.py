import json
import threading
import time

from pathlib import Path

import serial

# --- Config --- #
SERIAL_PORT = "COM9"
BAUD_RATE = 115200

# every pos/speed/acc list below follows this order
ARM_IDS = [7, 10, 6, 11]  
#ARM_IDS = [1]
ACC = 3        #  0 to 254, used when a pose gives none
SPEED = 1000   # default speed (steps/s, -3400..3400), used when a pose gives none and for x
# Zeroing only happens when you press z. The offset is saved in each servo, so every later run reads the
# same numbers; startup only reads and reports the offsets, it never writes them.
ZERO_TARGET = 0         # what the current pose reads after z: one number, or one per ARM_IDS entry.
                        # 0 puts each servo at the bottom of its 0-4095 limit; 2048 leaves room both ways.
TELEOP_INTERVAL = 0.5  # seconds between position prints in teleop (t)
# Angle limits written by a (every servo). The servo clamps every goal into min..max; 4096 steps per turn.
# Factory value was 0, 4095 (one turn). 12288 = 3 turns, so a goal of 12000 works.
# TEMPORARY: written with the servo's write lock on, so they last until the servo loses power, then go back to
# the stored 0, 4095. Registers 9-12 are not in the HX-30HM register list, so this is a test.
# Results on the bench (servo 1):
#   a (temporary) does nothing: the servo only reads its limits at power-up, so use A, then power-cycle.
#   (0, 0) saved = the servo does not move at all.  (0, 12288) saved = moves to 6000 and 12000 work (multi-turn).
#   (-30719, 30719) saved = full range both ways works (about 7.5 turns each way). The negative min uses the sign in
#   bit 15, like goal positions (bytes FF F7 FF 77).
ARM_LIMITS = (-30719, 30719)
# a saves each servo's limits here before its first write; b writes them back without a power-cycle.
LIMITS_BACKUP = Path(__file__).with_name("limits_backup.json")


def pose(pos, speed=None, acc=None):
    """One target, lists in arm order (the order of the full arm's ARM_IDS). 4096 steps per turn, 2048 = 180 deg.
    If ARM_IDS has fewer servos than a list, only the first len(ARM_IDS) entries are used (e.g. 2 bench servos
    get the first 2 values). speed / acc: one number for all, or a list in the same order."""
    return {"pos": pos, "speed": SPEED if speed is None else speed, "acc": ACC if acc is None else acc}


# --- Poses --- #
HOME    = pose([2048,  248,   1886,    2044],    speed=[400, 1040, 1000, 500])
REACH   = pose([2048, 1024, 0,    1500], speed=[1000, 800, 1000, 600])
GRAB    = pose([None, None, 2048, None], speed=800)
ROTATE    = pose([None, None, None, 1000], speed=200)
#LIFT    = pose([None, 1771, 433, None], speed=[0,1040,1000,0]) #1.04:1.00 ratio
LIFT    = pose([None, 1944, 2470, None], speed=[0,3000,1500,0]) #2.0:1.00 ratio
TO_UNCAPPER = pose([1794, 2930, 1948, None], speed=[1905,6945,3915,0]) #127:493:261 rtio
RELEASE = pose([None, None, 0,    None])

# --- Multi-turn test poses (press a with ARM_LIMITS first); with 2 servos only the first 2 values are used --- #
MT_HOME  = pose([2048, 2048, None, None], speed=300)     # inside one turn: works with any limits
MT_1TURN = pose([6000, 6000, None, None], speed=300)     # about 1.5 turns: only past 4095 if the limits change worked
MT_3TURN = pose([12000, 12000, None, None], speed=300)   # about 3 turns
# top of the range (needs ARM_LIMITS max 30719 saved with A + power-cycle). Faster so each move takes ~10-20 s.
MT_5TURN = pose([20000, 20000, None, None], speed=1500)  # about 4.9 turns
MT_7TURN = pose([30000, 30000, None, None], speed=1500)  # about 7.3 turns
MT_MAX   = pose([30719, 30719, None, None], speed=1500)  # the protocol maximum, about 7.5 turns
# negative direction (needs a negative ARM_LIMITS min saved with A + power-cycle)
MT_NEG_1TURN = pose([-6000, -6000, None, None], speed=1500)
MT_NEG_5TURN = pose([-20000, -20000, None, None], speed=1500)
MT_NEG_7TURN = pose([-30000, -30000, None, None], speed=1500)
MT_NEG_MAX   = pose([-30719, -30719, None, None], speed=1500)

# --- Sequences: lists of poses and waits --- #
PICK_UP = [LIFT,1.0,TO_UNCAPPER]
PUT_DOWN = [HOME]
PICK_AND_PLACE = [PICK_UP, 1.0, PUT_DOWN]   # sequences can contain other sequences

# --- keybinds (a single pose works too) --- #
KEYS = {
    "w": PICK_UP,
    "s": PUT_DOWN,
    "p": ROTATE,
    "h": HOME,
    "1": MT_HOME,
    "2": MT_1TURN,
    "3": MT_3TURN,
    "6": MT_5TURN,
    "7": MT_7TURN,
    "8": MT_MAX,
    "-2": MT_NEG_1TURN,   # type -2 then Enter
    "-6": MT_NEG_5TURN,
    "-7": MT_NEG_7TURN,
    "-8": MT_NEG_MAX,
}

start_pos = {}            # id -> position read at startup
latest_pos = None         # last "pos" reply
latest_offsets = None     # last "offsets" reply
latest_regs = None        # last "regs" reply
latest_zero = None        # last "zero" reply
pos_event = threading.Event()
offsets_event = threading.Event()
regs_event = threading.Event()
zero_event = threading.Event()
teleop_active = threading.Event()
ready_event = threading.Event()
stop_event = threading.Event()


def send(ser, msg):
    ser.write((json.dumps(msg, separators=(",", ":")) + "\n").encode("utf-8"))


def reader(ser):
    global latest_pos, latest_offsets, latest_regs, latest_zero
    while not stop_event.is_set():
        try:
            raw = ser.readline()
        except serial.SerialException as e:
            print(f"serial error: {e}")
            stop_event.set()
            return
        text = raw.decode("utf-8", errors="ignore").strip()
        if not text.startswith("{"):
            continue   # library debug lines (TX: / RX:) and boot noise
        try:
            msg = json.loads(text)
        except json.JSONDecodeError:
            continue
        kind = msg.get("type")
        if kind == "ready":
            ready_event.set()
        elif kind == "pos":
            latest_pos = msg
            pos_event.set()
        elif kind == "zero":
            latest_zero = msg
            zero_event.set()
        elif kind == "offsets":
            latest_offsets = msg
            offsets_event.set()
        elif kind == "regs":
            latest_regs = msg
            regs_event.set()
            continue   # printed decoded by the caller
        if teleop_active.is_set() and kind in ("pos", "ack"):
            continue   # teleop prints its own position lines
        print(f"\n[esp32] {text}\n> ", end="", flush=True)


def read_positions(ser, timeout=2.0):
    pos_event.clear()
    send(ser, {"cmd": "read", "ids": ARM_IDS})
    if not pos_event.wait(timeout):
        print("no position reply from the ESP32")
        return None
    return latest_pos


def read_regs(ser, addr, length, timeout=2.0):
    """Read-only: raw bytes of registers addr..addr+length-1 for every servo in ARM_IDS."""
    regs_event.clear()
    send(ser, {"cmd": "regs", "ids": ARM_IDS, "addr": addr, "len": length})
    if not regs_event.wait(timeout):
        print("no regs reply from the ESP32")
        return None
    return latest_regs


def word(b, i):
    return b[i] | (b[i + 1] << 8)


def offset_value(raw):
    """Position offset register: 11-bit magnitude with the sign in bit 11 (the library's encoding)."""
    mag = raw & 0x7FF
    return -mag if raw & 0x800 else mag


def show_offsets(ser):
    """Read-only check of the stored position offsets (registers 31-32). Nothing is written."""
    m = read_regs(ser, 31, 2)
    if not m:
        return
    for sid, b, ok in zip(m["ids"], m["data"], m["ok"]):
        if not ok:
            print(f"  servo {sid}: no reply")
            continue
        off = offset_value(word(b, 0))
        note = "raw positions" if off == 0 else "NOT ZERO: positions are shifted by this offset"
        print(f"  servo {sid}: offset {off} ({note})")


def show_limits(ser):
    """Read-only: angle limits (registers 9-12, min then max, as on Feetech STS servos; unverified for the
    HX-30HM) and the position offset."""
    m = read_regs(ser, 9, 4)
    if not m:
        return
    print_limits(m)
    print("position offsets (registers 31-32):")
    show_offsets(ser)


def print_limits(m):
    print("angle limits (registers 9-10 = min, 11-12 = max):")
    for sid, b, ok in zip(m["ids"], m["data"], m["ok"]):
        if not ok:
            print(f"  servo {sid}: no reply")
            continue
        print(f"  servo {sid}: min {signed_word(word(b, 0))}, max {signed_word(word(b, 2))}"
              f"   (bytes {' '.join(f'{x:02X}' for x in b)})")


def limit_bytes(value):
    """Low byte, high byte, -30719..30719. Negative values put the sign in bit 15 (magnitude in the rest), the
    same as goal positions (e.g. -30719 -> FF F7); tested on the HX-30HM."""
    if not -30719 <= value <= 30719:
        raise SystemExit(f"limit {value} must be -30719..30719")
    raw = (-value) | 0x8000 if value < 0 else value
    return [raw & 0xFF, raw >> 8]


def signed_word(raw):
    """Sign in bit 15, magnitude in the rest (the library's encoding for positions)."""
    return -(raw & 0x7FFF) if raw & 0x8000 else raw


def write_limits(ser, ids, rows, persist=False, timeout=10.0):
    """Write raw [minL, minH, maxL, maxH] rows to registers 9-12; returns the read-back.
    persist=True unlocks first, so they are kept after power-off."""
    regs_event.clear()
    send(ser, {"cmd": "set_limits", "ids": ids, "data": rows, "persist": 1 if persist else 0})
    if not regs_event.wait(timeout):
        print("no reply from the ESP32 after writing the limits")
        return None
    return latest_regs


def load_limits_backup():
    """{"servo id": [minL, minH, maxL, maxH]} from LIMITS_BACKUP, or {} if there is none yet."""
    if not LIMITS_BACKUP.exists():
        return {}
    return json.loads(LIMITS_BACKUP.read_text())


def widen_limits(ser, persist=False):
    """Save each servo's current limits (only servos not saved before), then write ARM_LIMITS to every servo
    in ARM_IDS. persist=True (key A) keeps them after power-off; b undoes either."""
    m = read_regs(ser, 9, 4)
    if not m or not all(m["ok"]):
        print("could not read the current limits from every servo: nothing written")
        return
    saved = load_limits_backup()
    new = {str(sid): b for sid, b in zip(m["ids"], m["data"]) if str(sid) not in saved}
    if new:
        saved.update(new)
        LIMITS_BACKUP.write_text(json.dumps(saved))
        print(f"saved the current limits of servo(s) {list(new)} to {LIMITS_BACKUP}")
    else:
        print(f"every servo already has a backup in {LIMITS_BACKUP}, kept (from before its first a)")
    lo, hi = ARM_LIMITS
    row = limit_bytes(lo) + limit_bytes(hi)
    m = write_limits(ser, ARM_IDS, [row] * len(ARM_IDS), persist)
    if m:
        print_limits(m)
        if persist:
            print("  SAVED in the servos. Power-cycle them, restart, press l (should still show these), then try 2.")
            print("  Undo: b (writes the saved originals back permanently), then power-cycle.")
        else:
            print("  temporary: lasts until the servos lose power (or b). Power-cycle + l should show the old limits.")


def restore_limits(ser):
    """Write back exactly the bytes saved by each servo's first a (servos in ARM_IDS only). Always permanent, so
    it also undoes A; the saved bytes are the servos' own stored values, so keeping them changes nothing."""
    saved = load_limits_backup()
    ids = [sid for sid in ARM_IDS if str(sid) in saved]
    missing = [sid for sid in ARM_IDS if str(sid) not in saved]
    if missing:
        print(f"no saved limits for servo(s) {missing}: left alone")
    if not ids:
        return
    data = [saved[str(sid)] for sid in ids]
    m = write_limits(ser, ids, data, persist=True)
    if m:
        print_limits(m)
        if all(m["ok"]) and m["data"] == data:
            print(f"restored. {LIMITS_BACKUP} can be deleted now (or kept; a will reuse it)")
        else:
            print("WARNING: the read-back doesn't match the backup, keep the file and try b again")


def zero_offsets(ser, target=None, timeout=10.0):
    """Write each servo's offset so its current pose reads `target` (ZERO_TARGET by default).
    The offset is stored in the servo, so the new numbering carries over to later sessions."""
    target = ZERO_TARGET if target is None else target
    zero_event.clear()
    send(ser, {"cmd": "zero", "ids": ARM_IDS, "target": target})
    if not zero_event.wait(timeout):
        print("no zero reply from the ESP32")
        return None
    m = latest_zero
    turned = []
    for sid, p, off, res in zip(m["ids"], m["pos"], m["offset"], m["result"]):
        print(f"  servo {sid}: {res} (position {p}, offset {off})")
        if res == "full turn off":
            turned.append(sid)
    if turned:
        print(f"WARNING: servo(s) {turned} read a whole turn (about 4096) away from the target.")
        print("  The offset is set, but the offset register can't remove a full turn (it only holds -2047..2047).")
        print("  Power-cycle those servos, restart this script, then press r: they should read the target.")
        print("  If they still read ~4096, the turn counter survives power-up: press k (built-in calibration) instead.")
    return m


def calibrate(ser, timeout=10.0):
    """The servo's own calibration: makes the current pose the middle (expected 2048) and clears the turn
    counter, which the offset can't do. Stored in the servo. Not confirmed on the HX-30HM: check the printout."""
    zero_event.clear()
    send(ser, {"cmd": "cali", "ids": ARM_IDS})
    if not zero_event.wait(timeout):
        print("no calibration reply from the ESP32")
        return None
    m = latest_zero
    for sid, p, off, res in zip(m["ids"], m["pos"], m["offset"], m["result"]):
        print(f"  servo {sid}: {res} (position {p}, offset {off})")
    print("  expected: every position about 2048. If not, power-cycle the servos and press r before trusting it.")
    return m


def clear_offsets(ser, timeout=10.0):
    """Set every servo's stored position offset to 0, so positions are raw and the same every session.
    Only offsets that are not already 0 get written."""
    offsets_event.clear()
    send(ser, {"cmd": "clear_offsets", "ids": ARM_IDS})
    if not offsets_event.wait(timeout):
        print("no offsets reply from the ESP32")
        return None
    m = latest_offsets
    for sid, was, now, ok in zip(m["ids"], m["was"], m["now"], m["ok"]):
        if not ok:
            print(f"  servo {sid}: could not clear the offset (read {now}, was {was})")
        elif was != 0:
            print(f"  servo {sid}: offset {was} -> 0")
        else:
            print(f"  servo {sid}: offset already 0")
    return m


def teleop(ser, interval=TELEOP_INTERVAL):
    """Release every servo so the arm can be moved by hand, print positions until Enter, then hold again.
    Copy a printed line into pose([...]) to save that pose."""
    stop_teleop = threading.Event()
    cali_request = threading.Event()   # k + y typed: calibrate at the next loop pass
    paused = threading.Event()         # stop printing positions while the confirm prompt is up

    def read_keys():
        try:
            while True:
                line = input().strip().lower()
                if line == "k":
                    paused.set()
                    answer = input("calibrate: current pose becomes ~2048, saved in the servos. type y to confirm: ")
                    if answer.strip().lower() == "y":
                        cali_request.set()
                    else:
                        print("cancelled")
                    paused.clear()
                elif line == "":
                    break
        except EOFError:
            pass
        stop_teleop.set()

    send(ser, {"cmd": "torque", "ids": ARM_IDS, "on": 0})
    teleop_active.set()
    print("teleop: torque off, move the arm by hand. Enter = stop and hold, k + Enter = calibrate this pose.")
    print(f"  ids: {ARM_IDS}")
    threading.Thread(target=read_keys, daemon=True).start()
    try:
        while not stop_teleop.is_set() and not stop_event.is_set():
            if cali_request.is_set():
                cali_request.clear()
                calibrate(ser)
                send(ser, {"cmd": "torque", "ids": ARM_IDS, "on": 0})   # keep the arm loose after calibrating
                reply = read_positions(ser)   # x must use the new numbering, not the old ~4096 values
                if reply:
                    start_pos.clear()
                    start_pos.update({sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok})
                    print(f"  startup position (used by x) is now {start_pos}")
            elif not paused.is_set():
                reply = read_positions(ser)
                if reply:
                    shown = [p if ok else None for p, ok in zip(reply["pos"], reply["ok"])]
                    print(f"  pos: {shown}")
            stop_teleop.wait(interval)
    finally:
        send(ser, {"cmd": "torque", "ids": ARM_IDS, "on": 1})
        teleop_active.clear()
        print("teleop off: holding the current position")


def move(ser, ids, positions, speed=SPEED, acc=ACC):
    """Send one move. A position of None skips that servo (its speed/acc entries are dropped too)."""
    def per_servo(v):
        return v if isinstance(v, list) else [v] * len(ids)

    speeds, accs = per_servo(speed), per_servo(acc)
    keep = [i for i, p in enumerate(positions) if p is not None]
    if not keep:
        return
    ids = [ids[i] for i in keep]
    positions = [positions[i] for i in keep]
    speeds = [speeds[i] for i in keep]
    accs = [accs[i] for i in keep]
    print(f"moving {ids} -> {positions} (speed {speeds}, acc {accs})")
    send(ser, {"cmd": "move", "ids": ids, "pos": positions, "acc": accs, "speed": speeds})


def first_n(value):
    """A list in arm order -> its first len(ARM_IDS) entries; a single number -> one per servo."""
    return value[:len(ARM_IDS)] if isinstance(value, list) else [value] * len(ARM_IDS)


def run(ser, step):
    """Run a pose, a wait (number of seconds), or a list of those (nested lists allowed)."""
    if stop_event.is_set():
        return
    if isinstance(step, dict):
        pos = first_n(step["pos"])
        if all(p is None for p in pos):
            print(f"this pose has no positions for the first {len(ARM_IDS)} servo(s): nothing moved")
            return
        move(ser, ARM_IDS, pos, first_n(step["speed"]), first_n(step["acc"]))
    elif isinstance(step, (int, float)):
        time.sleep(step)
    elif isinstance(step, list):
        for s in step:
            run(ser, s)
    else:
        raise TypeError(f"unknown step: {step!r}")


def check(step, name):
    """Catch list-length typos before anything moves. Longer lists are fine (extra entries are skipped);
    shorter ones would leave servos without a value."""
    if isinstance(step, dict):
        for field in ("pos", "speed", "acc"):
            val = step[field]
            if isinstance(val, list) and len(val) < len(ARM_IDS):
                raise SystemExit(f"{name}: '{field}' has {len(val)} values, ARM_IDS has {len(ARM_IDS)}")
    elif isinstance(step, list):
        for s in step:
            check(s, name)
    elif not isinstance(step, (int, float)):
        raise SystemExit(f"{name}: unknown step {step!r}")


def print_help():
    print("keys: " + ", ".join(KEYS) + " = sequences, x = back to startup, r = read, t = teleop, l = limits/offsets, z = zero offsets, u = undo zeroing, k = built-in calibration (pose -> 2048), a = widen angle limits (until power-off), A = widen and SAVE, b = restore saved limits (permanent), 4 / 5 = 6000 / 12000 via library write_pos, q = quit")


def main():
    for key, seq in KEYS.items():
        if key in ("x", "r", "t", "l", "z", "u", "k", "a", "A", "b", "4", "5", "q"):
            raise SystemExit(f"KEYS uses '{key}', which is a built-in key")
        check(seq, f"KEYS['{key}']")

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.2)   # opening the port resets the ESP32
    print(f"Connected to {SERIAL_PORT} @ {BAUD_RATE}")
    threading.Thread(target=reader, args=(ser,), daemon=True).start()

    if not ready_event.wait(3.0):
        print("no 'ready' from the ESP32 (it may not have reset), continuing")

    print("position offsets (read only):")
    show_offsets(ser)

    reply = read_positions(ser)
    if reply:
        for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]):
            if ok:
                start_pos[sid] = p
            else:
                print(f"servo {sid} did not reply; x will skip it")
    print(f"startup position: {start_pos}")
    print_help()

    try:
        while not stop_event.is_set():
            key = input("> ").strip()
            if key == "q":
                break
            elif key in KEYS:
                run(ser, KEYS[key])
            elif key == "x":
                if start_pos:
                    move(ser, list(start_pos.keys()), list(start_pos.values()))
                else:
                    print("no startup position recorded")
            elif key == "r":
                read_positions(ser)
            elif key == "t":
                teleop(ser)
            elif key == "l":
                show_limits(ser)
            elif key in ("a", "A", "b"):
                what = {"a": f"set the angle limits of {ARM_IDS} to min {ARM_LIMITS[0]}, max {ARM_LIMITS[1]} "
                             "until the servos lose power",
                        "A": f"SAVE angle limits min {ARM_LIMITS[0]}, max {ARM_LIMITS[1]} in servos {ARM_IDS} "
                             "(kept after power-off; b undoes it)",
                        "b": f"write back the limits saved in {LIMITS_BACKUP.name}, permanently"}[key]
                if input(f"this will {what}. type y to confirm: ").strip().lower() != "y":
                    print("cancelled")
                    continue
                if key == "b":
                    restore_limits(ser)
                else:
                    widen_limits(ser, persist=(key == "A"))
            elif key in ("4", "5"):
                target = MT_1TURN if key == "4" else MT_3TURN
                pos = first_n(target["pos"])
                ids = [sid for sid, p in zip(ARM_IDS, pos) if p is not None]
                pos = [p for p in pos if p is not None]
                print(f"write_pos (library, register 42 only) {ids} -> {pos}")
                send(ser, {"cmd": "move_simple", "ids": ids, "pos": pos})
            elif key in ("z", "u", "k"):
                what = {"z": f"make the current pose read {ZERO_TARGET} on every servo",
                        "u": "set every offset back to 0 (raw positions)",
                        "k": "run the servos' built-in calibration (current pose becomes ~2048, turn count cleared)"}[key]
                if input(f"this will {what}, saved in the servos. type y to confirm: ").strip().lower() != "y":
                    print("cancelled")
                    continue
                if key == "z":
                    zero_offsets(ser)
                elif key == "u":
                    clear_offsets(ser)
                else:
                    calibrate(ser)
                reply = read_positions(ser)   # the startup position used by x moves with the new numbering
                if reply:
                    start_pos.clear()
                    start_pos.update({sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok})
            elif key:
                print_help()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop_event.set()
        time.sleep(0.3)
        ser.close()
        print("closed")


if __name__ == "__main__":
    main()
