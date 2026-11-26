from XInput import *
import serial
import json
import ast
import time
import math
import threading
import rerun as rr
import logging
import random
from rerun.encodings import Angle, RotationAxisAngle

import protocol as proto   # binary messages (pc/protocol.py, mirrors lib/protocol/protocol.h); needs firmware/pc_master

# Signals a clean Ctrl+C shutdown from outside
stop_event = threading.Event()

# --- Serial config ---
SERIAL_PORT = "COM9"  
BAUD_RATE   = 115200
POLL_RATE   = 0.02    # set to 50 hz rn, just f = 1/number

# --- debug switches (set to True to see them; console printing every tick slows the loop) ---
PRINT_COMMANDS = False     # stick values, angle, rot vel, expected vel, loop time, TransAngle text log
PRINT_TELEMETRY = False    # odrv1-speed each telemetry packet

# --- Rerun Config ---
rr.init("Robocon2026")
rr.spawn()
startTime = time.time()

# --- Robot Variables ---
MAX_TRANS_SPEED = 4
MAX_ROT_SPEED = 2
KP = 0.01
KI = 1
KD = 0

ARM_IDS = [7, 10, 6, 11]      # every pos/speed/acc list follows this order (max ARM_MAX_SERVOS)
ARM_ACC = 10                   # default acceleration when a pose gives none (0..254)
ARM_SPEED = 1000              # default speed when a pose gives none (steps/s)
ARM_LIMITS = (-30719, 30719) #register map stuff to allow multiturn
ARM_CONFIG_PERIOD = 1.0       # seconds between config resends (a rebooted slave picks it up within this)
ARM_MAX_SERVOS = proto.ARM_MAX   # slave capacity (ARM_MAX in protocol.h)

# in order of indexing
BUTTON_ORDER = [
    "DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT",
    "START", "BACK", "LEFT_THUMB", "RIGHT_THUMB",
    "LEFT_SHOULDER", "RIGHT_SHOULDER", "A", "B", "X", "Y",
]


ZERO_YAW_BUTTON = "BACK" #view button on the left
CLEAR_ERRORS_BUTTON = "START" #menu button on the right
ARM_ESTOP_BUTTON = "DPAD_DOWN"  # arm e-stop: stops the sequence, servos freeze where they are
ARM_ESTOP_CLEAR_BUTTON = "DPAD_UP"  # clears the e-stop; the shoulders do nothing until then


ODRIVE_ERRORS = {
    0x00000001: "INITIALIZING",
    0x00000002: "SYSTEM_LEVEL",
    0x00000004: "TIMING_ERROR",
    0x00000008: "MISSING_ESTIMATE",
    0x00000010: "BAD_CONFIG",
    0x00000020: "DRV_FAULT",
    0x00000040: "MISSING_INPUT",
    0x00000100: "DC_BUS_OVER_VOLTAGE",
    0x00000200: "DC_BUS_UNDER_VOLTAGE",
    0x00000400: "DC_BUS_OVER_CURRENT",
    0x00000800: "DC_BUS_OVER_REGEN_CURRENT",
    0x00001000: "CURRENT_LIMIT_VIOLATION",
    0x00002000: "MOTOR_OVER_TEMP",
    0x00004000: "INVERTER_OVER_TEMP",
    0x00008000: "VELOCITY_LIMIT_VIOLATION",
    0x00010000: "POSITION_LIMIT_VIOLATION",
    0x01000000: "WATCHDOG_TIMER_EXPIRED",
    0x02000000: "ESTOP_REQUESTED",
    0x04000000: "SPINOUT_DETECTED",
    0x08000000: "BRAKE_RESISTOR_DISARMED",
    0x10000000: "THERMISTOR_DISCONNECTED",
    0x40000000: "CALIBRATION_ERROR",
}



def pose(pos, speed=None, acc=None):
    #4096 steps = one full revolution
    return {"pos": pos, "speed": ARM_SPEED if speed is None else speed, "acc": ARM_ACC if acc is None else acc}


# --- Poses (copied from servo_json_bridge/arm_control.py) --- #
HOME    = pose([2048,  248,   1886,    2044],    speed=[400, 1040, 1000, 500])
REACH   = pose([2048, 1024, 0,    1500], speed=[1000, 800, 1000, 600])
GRAB    = pose([None, None, 2048, None], speed=800)
ROTATE    = pose([None, None, None, 1000], speed=200)
#LIFT    = pose([None, 1771, 433, None], speed=[0,1040,1000,0]) #1.04:1.00 ratio
LIFT    = pose([None, 1944, 2470, None], speed=[0,3000,1500,0]) #2.0:1.00 ratio
TO_UNCAPPER = pose([1794, 2930, 1948, None], speed=[1905,6945,3915,0]) #127:493:261 ratio
RELEASE = pose([None, None, 0,    None])

# --- Sequences: lists of poses and waits (nested lists allowed) --- #
PICK_UP = [LIFT,1.0,TO_UNCAPPER]
PUT_DOWN = [HOME]
PICK_AND_PLACE = [PICK_UP, 1.0, PUT_DOWN]   # sequences can contain other sequences

# --- Shoulder buttons (arm_control.py: w = PICK_UP, s = PUT_DOWN) --- #
LEFT_SEQUENCE  = PICK_UP
RIGHT_SEQUENCE = PUT_DOWN

MOTOR_NAMES = ["TRodrv1", "TLodrv2", "BLodrv3", "BRodrv4"]
lastErrors = [0, 0, 0, 0]

controllerConnected = False

set_deadzone(DEADZONE_TRIGGER, 10)


# --- arm sequencer state (non-blocking: advanced once per loop tick) --- #
arm_steps = []            # flattened sequence: poses (dicts) and waits (numbers)
arm_index = 0             # next step to run
arm_next_time = 0.0       # time.time() when the next step may run
arm_latched = None        # "LEFT" / "RIGHT": the shoulder whose sequence was started last
arm_n = random.randint(1, 60000)   # target counter; random start so a restarted script can't repeat the slave's last n
arm_target = None         # {"n":..,"p":[..],"s":[..],"a":[..]} or {"n":..,"stop":1}: the latest target
arm_acked_n = None        # armAckN from the robot's telemetry; ARM_TGT is resent every tick until it equals arm_n
arm_config_time = 0.0     # time.time() of the last ARM_CFG record sent
tx_seq = 0                # packet sequence number (wraps at 256)
frame_reader = proto.FrameReader()
arm_estop_held = False    # e-stop button state last tick (acts on the press, not while held)
arm_estopped = False      # True from an e-stop until the clear button: shoulders ignored meanwhile


def arm_flatten(step, out):
    if isinstance(step, dict):
        out.append(step)
    elif isinstance(step, (int, float)):
        out.append(float(step))
    elif isinstance(step, list):
        for s in step:
            arm_flatten(s, out)
    else:
        raise TypeError(f"unknown arm step: {step!r}")
    return out

def arm_first_n(value):
    """A list in ARM_IDS order -> its first len(ARM_IDS) entries; a single number -> one per servo."""
    return list(value[:len(ARM_IDS)]) if isinstance(value, list) else [value] * len(ARM_IDS)


def arm_clamp_speed(sp):
    """The servo library (and the bench bridge) clamp speed to -3400..3400; doing it here keeps packets short."""
    return max(-3400, min(3400, sp))


def arm_check(step, name):
    """Catch typos at startup, before anything moves: short lists, positions outside ARM_LIMITS,
    speeds / accelerations out of range."""
    lo, hi = ARM_LIMITS
    for s in arm_flatten(step, []):
        if not isinstance(s, dict):
            continue
        for field in ("pos", "speed", "acc"):
            val = s[field]
            if isinstance(val, list) and len(val) < len(ARM_IDS):
                raise SystemExit(f"{name}: '{field}' has {len(val)} values, ARM_IDS has {len(ARM_IDS)}")
        for sid, p, sp, a in zip(ARM_IDS, arm_first_n(s["pos"]), arm_first_n(s["speed"]), arm_first_n(s["acc"])):
            if p is not None and not lo <= p <= hi:
                raise SystemExit(f"{name}: servo {sid} position {p} is outside ARM_LIMITS {ARM_LIMITS}")
            if p is not None and not -3400 <= sp <= 3400:   # the library clamps it (same as arm_control.py)
                print(f"WARNING {name}: servo {sid} speed {sp} is outside -3400..3400, runs at {arm_clamp_speed(sp)}")
            if not 0 <= a <= 254:
                raise SystemExit(f"{name}: servo {sid} acc {a} is outside 0..254")


def arm_check_config():
    lo, hi = ARM_LIMITS
    if not 1 <= len(ARM_IDS) <= ARM_MAX_SERVOS:
        raise SystemExit(f"ARM_IDS needs 1..{ARM_MAX_SERVOS} servos, has {len(ARM_IDS)}")
    if not -30719 <= lo < hi <= 30719:
        raise SystemExit(f"ARM_LIMITS {ARM_LIMITS} must be min < max within -30719..30719 (0, 0 freezes the servo)")
    if not 0 <= ARM_ACC <= 254 or not -3400 <= ARM_SPEED <= 3400:
        raise SystemExit("ARM_ACC must be 0..254 and ARM_SPEED -3400..3400")


def arm_config_record():
    """ARM_CFG for the slave: servo IDs, angle limits, heading PID gains (once a second, not every tick)."""
    return proto.arm_config_record(ARM_IDS, ARM_LIMITS, KP, KI, KD)


def arm_target_record():
    """ARM_TGT for the current target (a None position = leave that servo alone)."""
    if arm_target.get("stop"):
        return proto.arm_target_record(arm_target["n"], stop=True)
    return proto.arm_target_record(arm_target["n"], arm_target["p"], arm_target["s"], arm_target["a"])


def arm_check_packet_size():
    """Worst case packet (CMD + ARM_TGT + ARM_CFG) must fit one ESP-NOW frame; checked once at startup."""
    global arm_target
    saved = arm_target
    arm_target = {"n": 1, "p": [0] * len(ARM_IDS), "s": [0] * len(ARM_IDS), "a": [0] * len(ARM_IDS)}
    size = len(proto.encode_packet(0, [proto.cmd_record(0, 0, 0), arm_target_record(), arm_config_record()]))
    arm_target = saved
    if size > proto.MAX_PACKET:
        raise SystemExit(f"worst-case packet is {size} B, over {proto.MAX_PACKET}")


def arm_start(sequence, now):
    """Drop whatever is running and start `sequence` immediately."""
    global arm_steps, arm_index, arm_next_time
    arm_steps = arm_flatten(sequence, [])
    arm_index = 0
    arm_next_time = now
    arm_tick(now)


def arm_tick(now):
    """Run every step that is due: a pose becomes the new target, a number starts a wait."""
    global arm_index, arm_next_time, arm_n, arm_target
    while arm_index < len(arm_steps) and now >= arm_next_time:
        step = arm_steps[arm_index]
        arm_index += 1
        if isinstance(step, dict):
            arm_n = arm_n % 65535 + 1
            arm_target = {"n": arm_n, "p": arm_first_n(step["pos"]),
                          "s": [arm_clamp_speed(sp) for sp in arm_first_n(step["speed"])],
                          "a": arm_first_n(step["acc"])}
            print(f"arm step n={arm_n}: pos {arm_target['p']} speed {arm_target['s']} acc {arm_target['a']}")
        else:
            arm_next_time = now + step


def arm_estop():
    """Drop the running sequence and tell the slave to freeze every arm servo at its current position.
    Either shoulder starts a sequence again afterwards."""
    global arm_steps, arm_index, arm_latched, arm_n, arm_target
    arm_steps = []
    arm_index = 0
    arm_latched = None
    arm_n = arm_n % 65535 + 1
    arm_target = {"n": arm_n, "stop": 1}
    print(f"arm: E-STOP (n={arm_n})")


def arm_buttons(left, right, estop, clear, now):
    """E-stop wins. Once stopped, the shoulders are ignored until the clear button is pressed.
    Latch: a shoulder only counts if it differs from the last one that counted. Both shoulders held = ignored."""
    global arm_latched, arm_estop_held, arm_estopped
    if estop:
        if not arm_estop_held:   # once per press, not every tick it is held
            arm_estop()
        arm_estop_held = True
        arm_estopped = True
        return
    arm_estop_held = False
    if arm_estopped:
        if not clear:
            return
        arm_estopped = False
        print("arm: e-stop cleared, shoulders active again")
    if left and right:
        return
    if left and arm_latched != "LEFT":
        arm_latched = "LEFT"
        print("arm: LEFT sequence")
        arm_start(LEFT_SEQUENCE, now)
    elif right and arm_latched != "RIGHT":
        arm_latched = "RIGHT"
        print("arm: RIGHT sequence")
        arm_start(RIGHT_SEQUENCE, now)


arm_check_config()
arm_check_packet_size()
arm_check(LEFT_SEQUENCE, "LEFT_SEQUENCE")
arm_check(RIGHT_SEQUENCE, "RIGHT_SEQUENCE")
for _name in ("HOME", "REACH", "GRAB", "ROTATE", "LIFT", "TO_UNCAPPER", "RELEASE", "PICK_AND_PLACE"):
    arm_check(globals()[_name], _name)   # unused poses too, so a typo shows before you map one to a button


def drawController():
    rr.log("robot/cmd/gate", rr.Ellipses2D(centers=[(0, 0), (20,-20)], half_sizes=[(MAX_TRANS_SPEED, MAX_TRANS_SPEED), (MAX_ROT_SPEED*3, MAX_ROT_SPEED*3)]), static=True)

def rrRobotLogs(robotTelemetry):
    rr.log("robot/motors/TRodrv1-speed", rr.Scalars(robotTelemetry["odrv1-speed"]))
    rr.log("robot/motors/TLodrv2-speed", rr.Scalars(robotTelemetry["odrv2-speed"]))
    rr.log("robot/motors/BLodrv3-speed", rr.Scalars(robotTelemetry["odrv3-speed"]))
    rr.log("robot/motors/BRodrv4-speed", rr.Scalars(robotTelemetry["odrv4-speed"]))

    errors = robotTelemetry.get("err", [0, 0, 0, 0])
    states = robotTelemetry.get("state", [0, 0, 0, 0])
    for i in range(4):
        rr.log("robot/errors/" + MOTOR_NAMES[i], rr.Scalars(errors[i]))
        rr.log("robot/states/" + MOTOR_NAMES[i], rr.Scalars(states[i]))

        # only when the code changes we print errors
        if errors[i] != lastErrors[i]:
            lastErrors[i] = errors[i]
            if errors[i] == 0:
                print(f"{MOTOR_NAMES[i]}: errors cleared")
                rr.log("logs", rr.TextLog(f"{MOTOR_NAMES[i]}: errors cleared", level=rr.TextLogLevel.INFO))
            else:
                names = []
                for flag in ODRIVE_ERRORS: #looks thru each error flag
                    if errors[i] & flag: #compare if bit is set in reported error to the same bit in flag 
                        names.append(ODRIVE_ERRORS[flag])
                message = f"{MOTOR_NAMES[i]}: {hex(errors[i])} " + ", ".join(names)
                print(message)
                rr.log("logs", rr.TextLog(message, level=rr.TextLogLevel.ERROR))

    headings = robotTelemetry.get("hdg", [0, 0, 0])
    rr.log("robot/heading/target", rr.Scalars(headings[0]))
    rr.log("robot/heading/yaw", rr.Scalars(headings[1]))
    rr.log("robot/heading/correction", rr.Scalars(headings[2]))


def get_controller_payload(controller_index=0):
    try:
        state = get_state(controller_index)
    except XInputNotConnectedError:
        return -1

    buttons  = get_button_values(state)
    triggers = get_trigger_values(state)
    thumbs   = get_thumb_values(state)

    #  "buttons" is indexed in the same order as BUTTON_ORDER
    #   0 DPAD_UP        8  LEFT_SHOULDER
    #   1 DPAD_DOWN      9  RIGHT_SHOULDER
    #   2 DPAD_LEFT      10 A
    #   3 DPAD_RIGHT     11 B
    #   4 START          12 X
    #   5 BACK           13 Y
    #   6 LEFT_THUMB
    #   7 RIGHT_THUMB
    leftShoulder   = buttons["LEFT_SHOULDER"]
    rightShoulder  = buttons["RIGHT_SHOULDER"]
    # joysticks = [[left_x, left_y], [right_x, right_y]]
    #deadzone implementation
    leftX = thumbs[0][0] if abs(thumbs[0][0]) > 0.08 else 0
    leftY = thumbs[0][1] if abs(thumbs[0][1]) > 0.08 else 0
    rightY = thumbs[1][0] if abs(thumbs[1][0]) > 0.08 else 0


    #omni drive from the latest joystick values
    transVel = round(directionalTrig(leftX, leftY, 45)[0] * MAX_TRANS_SPEED, 3) # translational velocity * speed
    transAngle = round(directionalTrig(leftX, leftY, 45)[1], 3)
    cmdRot = round(rightY * MAX_ROT_SPEED, 3) # rotational velocity * speed


    rr.log("robot/cmd", rr.Transform3D(rotation=rr.RotationAxisAngle(axis=[1, 0, 0], angle=rr.Angle(rad=math.pi)),))
   # rr.log("robot/cmd/transVel", rr.Arrows3D(origins=[0,0,0], vectors=[leftX,leftY,0],radii=0.025))
    rr.log("robot/cmd/transVel", rr.Points2D([[leftX * MAX_TRANS_SPEED, leftY * MAX_TRANS_SPEED]], radii=MAX_TRANS_SPEED * 0.4))
    rr.log("robot/cmd/cmdRot", rr.Points2D([cmdRot*MAX_ROT_SPEED+20,-20],radii=MAX_ROT_SPEED * 0.4 * 2))  
    if PRINT_COMMANDS:
        rr.log("logs", rr.TextLog(f"TransAngle: {transAngle}",level=rr.TextLogLevel.INFO))
        print()
        print(f"normalised: {transVel}")
        print(f"angle: {transAngle}")
        print(f"rot vel is: {cmdRot}")
        print(f"expected vel: {transVel * math.sin(transAngle) if (math.sin(transAngle) != 0) else transVel}")

    #send translational velocity and translational angle, and rotation. slave side convert back 

    # rightPower = map((int)((leftY + rightX) * 255), -255, 255)

    button_bits = 0   # bit i = BUTTON_ORDER[i]
    for i, name in enumerate(BUTTON_ORDER):
        if buttons[name]:
            button_bits |= 1 << i

    if buttons[ZERO_YAW_BUTTON]:
        set_vibration(0, 3000, 3000)

    now = time.time()
    arm_buttons(leftShoulder, rightShoulder, buttons[ARM_ESTOP_BUTTON], buttons[ARM_ESTOP_CLEAR_BUTTON], now)
    arm_tick(now)

    return build_packet(now, transVel, transAngle, cmdRot, button_bits,
                        buttons[ZERO_YAW_BUTTON], buttons[CLEAR_ERRORS_BUTTON])


def build_packet(now, transVel, transAngle, cmdRot, button_bits, zero_yaw, clear_errors):
    """One radio packet per tick, framed for serial: CMD always; ARM_TGT until the robot echoes its n back in
    telemetry; ARM_CFG once every ARM_CONFIG_PERIOD (KP / KI / KD ride there, not in every packet)."""
    global tx_seq, arm_config_time
    records = [proto.cmd_record(transVel, transAngle, cmdRot, button_bits, zero_yaw, clear_errors)]
    if arm_target is not None and arm_acked_n != arm_target["n"]:   # nothing until the first shoulder press
        records.append(arm_target_record())
    if now - arm_config_time >= ARM_CONFIG_PERIOD:
        records.append(arm_config_record())
        arm_config_time = now
    pkt = proto.encode_packet(tx_seq, records)
    tx_seq = (tx_seq + 1) & 0xFF
    return proto.frame(pkt)


def normalise(value, min, max):
    return (value-(min))/(max-min)

def directionalTrig(x, y, baseAngle):
    hypotenuse = (x**2 + y**2)**0.5
    try:
        angle = math.acos(y / hypotenuse) #radians unit
    except:
        angle = 0
    if y < 0:
        #angle = 360 - angles
        angle = angle
    if x < 0:
        angle *=-1
    # angle = (angle - 90) % 180
    return (hypotenuse,angle+math.radians(baseAngle))

drawController()

def serial_loop():
    global controllerConnected, arm_config_time
    ser = None
    while not stop_event.is_set():
        currentTime = time.time()
        rr.set_time("my_timeline", duration=currentTime - startTime)
        if PRINT_COMMANDS:
            print(f"time: {currentTime - startTime}")
                    
        if ser is None or not ser.is_open:
            try:
                ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
                print(f"Connected to {SERIAL_PORT} @ {BAUD_RATE} baud")
                arm_config_time = 0.0   # send the arm config straight away on (re)connect
            except serial.SerialException as e:
                print(f"Serial error: {e}, retry in 2s")
                time.sleep(2)
                continue

        try:
            payload = get_controller_payload(0)   # framed packet (ARM_CFG rides in it once a second)
            if payload != -1:
                ser.write(payload)
                if not controllerConnected:
                    controllerConnected = True

            else:
                print("No controller detected")
                controllerConnected = False
        except serial.SerialException as e:
            print(f"Write error: {e}  (USB dropped? reconnecting)")
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            time.sleep(0.5)
            continue   # reopen at the top of the loop instead of crashing on ser.in_waiting

        try:
            read_robot_messages(ser)
        except (serial.SerialException, OSError) as e:
            print(f"Read error: {e}  (USB dropped? reconnecting)")
            ser = None
            continue

        time.sleep(max(0, currentTime + POLL_RATE - time.time()))

    if ser and ser.is_open:
        ser.close()


IMU_ERR_NAMES = {0: "ok", 2: "address NACK", 4: "NACK", 5: "timeout / stuck bus", 6: "short read"}
last_imu_err = 0


def read_robot_messages(ser):
    """Decode every frame the master has sent back (TELEM from the robot, LOG from the master).
    Raises SerialException if the USB port went away."""
    global arm_acked_n, last_imu_err
    n = ser.in_waiting
    if not n:
        return
    bad_before = frame_reader.bad
    for pkt in frame_reader.feed(ser.read(n)):
        try:
            _seq, records = proto.decode_packet(pkt)
        except ValueError as e:
            print(f"[master] bad packet: {e}")
            continue
        for rtype, payload in records:
            if rtype == proto.TELEM and len(payload) == proto.TELEM_FMT.size:
                robotDict = proto.decode_telem(payload)
                arm_acked_n = robotDict["armAckN"]   # stops ARM_TGT resends once it matches
                if PRINT_TELEMETRY:
                    print(robotDict["odrv1-speed"])
                rrRobotLogs(robotDict)
                rr.log("robot/imu/i2c_err", rr.Scalars(robotDict["imuErr"]))
                if robotDict["imuErr"] != last_imu_err:
                    last_imu_err = robotDict["imuErr"]
                    msg = f"IMU I2C: {IMU_ERR_NAMES.get(last_imu_err, last_imu_err)}"
                    print(msg)
                    rr.log("logs", rr.TextLog(msg, level=rr.TextLogLevel.WARN if last_imu_err else rr.TextLogLevel.INFO))
            elif rtype == proto.LOG:
                print(f"[master] {payload.decode('utf-8', errors='replace')}")
    if frame_reader.bad != bad_before:   # boot text from the master, or a corrupted frame
        print(f"[master] undecodable bytes: {bytes(frame_reader.junk).decode('ascii', errors='replace')!r}")

while True:
    serial_loop()