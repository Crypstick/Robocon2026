"""Python port of src/robot_slave/robot_slave.cpp: what the robot does with the PC's packets.

Each method names the firmware function it mirrors; when the firmware changes, change the matching method here.
Not ported (no hardware in the sim): CAN health, ODrive errors / states (reported as healthy closed loop),
servo presence checks (all present), IMU errors (none).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import protocol as proto   # noqa: E402  (the one copy of the protocol, shared with the controller script)

import config as C          # noqa: E402

ODRIVE_CLOSED_LOOP = 8


DEFAULT_LIM = (-30719, 30719)   # multi-turn range, for servos ARM_CFG gives no limits for
MANUAL_LINK_LOST = 0.3          # s, MANUAL_LINK_LOST_MS in the firmware


class RobotSlave:
    def __init__(self):
        self.boot_time = None
        self.reset_drive()
        # arm: fallback ids until ARM_CFG arrives (the script sends ARM_IDS in this order)
        self.arm_ids = [C.SERVO_IDS[r] for r in ("gripper", "elbow", "shoulder", "wrist_rotate", "wrist_down", "uncapper")]
        self.lims = {}               # per servo id (min, max) from ARM_CFG; others use DEFAULT_LIM
        self.grip_load, self.grip_load_ms, self.grip_hold_max, self.grip_timeout_ms = 600, 150, 800, 5000
        self.arm_last_n = -1
        self.pending = None          # (use, pos, speed, acc, grip, rel, manual) or ("stop", mask)
        self.manual_ids = set()      # servos on their way to a manual-mode goal (armManualMask)
        # uncap (ARM_UNCAP): no wrist load in the sim, so the cap simply comes off after CAP_OFF_TURNS uncapper turns
        self.cap_state, self.cap_tries, self.cap = proto.CAP_IDLE, 0, None
        self.rx_dropped = 0
        self.tx_seq = 0
        # servos by id: present position, goal, speed (steps/s)
        self.servo = {}
        for role, sid in C.SERVO_IDS.items():
            p = C.HOME_STEPS[role]
            self.servo[sid] = {"pos": float(p), "goal": float(p), "speed": float(C.SERVO_MAX_SPEED)}
        # gripper state machine (gripBegin / gripPoll)
        self.grip_state = proto.GRIP_IDLE
        self.grip_active = False
        self.grip_start = 0.0
        self.grip_touch_since = None
        self.grip_block = None       # gripper can't close past this (something is between the jaws)
        self.grip_stop_pos = proto.GRIP_POS_UNKNOWN
        self.grip_load_now = C.GRIP_FREE_LOAD
        self.start_token, self.start_mask, self.start_pos = 0, 0, {}   # start-relative servos (ArmConfigTail)
        self.events = []             # ("gripped",) for the simulator

    def reset_drive(self):
        self.trans_vel = self.trans_angle = self.cmd_rot = 0.0
        self.zero_yaw_cmd = self.last_zero_yaw_cmd = False
        self.last_message = -1e9
        self.kp, self.ki, self.kd = 0.01, 1.0, 0.0
        self.past_error = 0.0
        self.heading_target = self.current_yaw = self.heading_corr = 0.0
        self.zero_offset = 0.0
        self.imu_zeroed = False
        self.wheel = [0.0] * 4       # ODrive velocity estimates TR, TL, BL, BR (turns/s), after the ramp
        self.wheel_cmd = [0.0] * 4

    @property
    def gripper_id(self):
        return C.SERVO_IDS["gripper"]

    # ---- handlePacket() ----
    def handle_packet(self, pkt, now):
        try:
            _seq, records = proto.decode_packet(pkt)
        except ValueError:
            self.rx_dropped = (self.rx_dropped + 1) & 0xFF
            return
        for rtype, p in records:
            if rtype == proto.CMD and len(p) == proto.CMD_FMT.size:
                tv, ta, cr, _buttons, flags = proto.CMD_FMT.unpack(p)
                if not (math.isfinite(tv) and math.isfinite(ta) and math.isfinite(cr)):
                    continue
                self.trans_vel, self.trans_angle, self.cmd_rot = tv, ta, cr
                self.zero_yaw_cmd = bool(flags & proto.CMD_ZERO_YAW)
            elif rtype == proto.ARM_TGT and len(p) >= proto.ARM_HEAD_FMT.size:
                n, flags, mask, rel_mask, count = proto.ARM_HEAD_FMT.unpack(p[:proto.ARM_HEAD_FMT.size])
                if flags & proto.ARM_UNCAP:
                    if len(p) == proto.ARM_HEAD_FMT.size + proto.UNCAP_FMT.size and n != self.arm_last_n:
                        self.arm_last_n = n
                        self.pending = ("uncap", proto.UNCAP_FMT.unpack(p[proto.ARM_HEAD_FMT.size:]))
                    continue
                if count > proto.ARM_MAX or len(p) != proto.ARM_HEAD_FMT.size + count * proto.ARM_SERVO_FMT.size:
                    continue
                self.arm_receive(n, flags, mask, count, p[proto.ARM_HEAD_FMT.size:], rel_mask)
            elif rtype == proto.ARM_CFG and len(p) >= 1 and 1 <= p[0] <= proto.ARM_MAX \
                    and len(p) == 1 + p[0] * (1 + proto.ARM_LIM_FMT.size) + proto.ARM_CFG_TAIL_FMT.size:
                k = p[0]
                ids = list(p[1:1 + k])
                off = 1 + k
                for sid in ids:
                    lo, hi = proto.ARM_LIM_FMT.unpack(p[off:off + proto.ARM_LIM_FMT.size])
                    off += proto.ARM_LIM_FMT.size
                    if (lo, hi) != (0, 0):               # (0, 0) = keep what the servo has stored
                        self.lims[sid] = (lo, hi)
                kp, ki, kd, gl, glms, ghm, gto, *_stall, start_mask, start_token = \
                    proto.ARM_CFG_TAIL_FMT.unpack(p[off:])   # no stalls in the sim
                if start_token != self.start_token:   # the PC script (re)started: read the start-relative servos
                    self.start_token = start_token
                    self.start_pos = {sid: round(self.servo[sid]["pos"]) for i, sid in enumerate(ids)
                                      if start_mask >> i & 1 and sid in self.servo}
                self.start_mask = start_mask
                self.arm_ids = ids
                if math.isfinite(kp) and math.isfinite(kd):
                    self.kp, self.ki, self.kd = kp, ki, kd
                self.grip_load, self.grip_load_ms, self.grip_hold_max, self.grip_timeout_ms = gl, glms, ghm, gto
        self.last_message = now

    # ---- armReceive() ----
    def arm_receive(self, n, flags, mask, count, body, rel_mask=0):
        if n == self.arm_last_n:
            return                                   # a resend of the target we already have
        self.arm_last_n = n
        if flags & proto.ARM_STOP:
            self.pending = ("stop", mask)
            return
        use, pos, speed, acc = [], [], [], []
        for i in range(count):
            p, s, a = proto.ARM_SERVO_FMT.unpack(body[i * 5:i * 5 + 5])
            use.append(bool(mask & (1 << i)))
            pos.append(p), speed.append(s), acc.append(a)
        rel = [bool(rel_mask & (1 << i)) for i in range(count)]
        if flags & proto.ARM_SQUEEZE:
            return                                   # torque limit only: nothing moves
        if flags & (proto.ARM_SPIN | proto.ARM_SPIN_STOP):
            self.pending = ("spin", use, speed, bool(flags & proto.ARM_SPIN))
            return
        self.pending = (use, pos, speed, acc, bool(flags & proto.ARM_GRIP), rel, bool(flags & proto.ARM_MANUAL))

    def _idx(self, sid):
        return self.arm_ids.index(sid) if sid in self.arm_ids else -1

    # ---- armApply() + armFreeze() ----
    def arm_apply(self, now):
        if self.pending is None:
            return
        pend, self.pending = self.pending, None
        gi = self._idx(self.gripper_id)
        if pend[0] == "uncap":
            v = pend[1]
            if max(v[0], v[1]) >= len(self.arm_ids):
                self.cap_state = proto.CAP_STOPPED
                return
            self.cap = {"uncap": self.arm_ids[v[1]], "speed": max(-C.SERVO_MAX_SPEED, min(C.SERVO_MAX_SPEED, v[2])), "detect": v[4], "cap_turns": v[17] / 100,
                        "timeout": v[18] / 1000, "start": now, "turned": 0.0}
            self.cap_state, self.cap_tries = proto.CAP_RUNNING, 0
            return
        if self.cap is not None and (pend[0] == "stop" or (pend[0] != "spin" and self._cap_servo_used(pend[0]))):
            self.cap, self.cap_state = None, proto.CAP_STOPPED   # e-stop, or a new goal for the uncapper
        if pend[0] == "stop":
            mask = pend[1]
            if self.grip_active and (mask == 0 or (gi >= 0 and mask & (1 << gi))):
                self.grip_active = False
                self.grip_state = proto.GRIP_IDLE
            for i, sid in enumerate(self.arm_ids):
                if sid in self.servo and (mask == 0 or mask & (1 << i)):
                    self.servo[sid]["goal"] = self.servo[sid]["pos"]
                    self.manual_ids.discard(sid)
                    self.servo[sid]["spin"] = False
            return
        if pend[0] == "spin":                        # velocity mode: a goal far away at that speed / stop here
            _, use, speed, on = pend
            for i, sid in enumerate(self.arm_ids[:len(use)]):
                if use[i] and sid in self.servo:
                    s = self.servo[sid]
                    s["spin"] = on and speed[i] != 0
                    s["goal"] = s["pos"] + (1e6 if speed[i] > 0 else -1e6) if s["spin"] else s["pos"]
                    s["speed"] = float(min(abs(speed[i]), C.SERVO_MAX_SPEED) or C.SERVO_MAX_SPEED)
            return
        use, pos, speed, acc, grip, rel, manual = pend
        if gi >= 0 and gi < len(use) and use[gi]:
            if self.grip_active:
                self.grip_active = False             # a new goal for the gripper replaces the grip
                self.grip_state = proto.GRIP_IDLE
            self.grip_stop_pos = proto.GRIP_POS_UNKNOWN
            self.release_block()                     # the gripper moves: whatever it held is let go
        for i, sid in enumerate(self.arm_ids[:len(use)]):
            if use[i] and sid in self.servo:
                lo, hi = self.lims.get(sid, DEFAULT_LIM)
                s = self.servo[sid]
                if not rel[i] and self.start_mask >> i & 1:
                    if sid not in self.start_pos:
                        continue                         # start not read: goal skipped
                    target = self.start_pos[sid] + pos[i]
                else:
                    target = s["pos"] + pos[i] if rel[i] else pos[i]   # by(...): current position + amount
                s["goal"] = float(max(lo, min(hi, target)))
                if manual:
                    self.manual_ids.add(sid)
                else:
                    self.manual_ids.discard(sid)
                s["spin"] = False
                s["speed"] = float(min(abs(speed[i]), C.SERVO_MAX_SPEED) or C.SERVO_MAX_SPEED)
        if grip:
            for i, sid in enumerate(self.arm_ids[:len(use)]):
                if use[i]:
                    self.grip_begin(sid, now)
                    break

    # ---- armManualLinkCheck() ----
    def manual_link_check(self, now):
        if now - self.last_message <= MANUAL_LINK_LOST:
            return
        for sid in self.manual_ids:
            self.servo[sid]["goal"] = self.servo[sid]["pos"]
        self.manual_ids.clear()

    # ---- gripBegin() / gripPoll() ----
    def grip_begin(self, sid, now):
        if sid != self.gripper_id:
            return
        self.grip_active = True
        self.grip_state = proto.GRIP_CLOSING
        self.grip_start = now
        self.grip_touch_since = None

    def grip_poll(self, now, contact_steps):
        """contact_steps: gripper position where the jaws would touch the item between them (None = nothing)."""
        g = self.servo[self.gripper_id]
        closes_up = C.GRIP_CLOSED_STEPS > C.GRIP_OPEN_STEPS
        if not self.grip_active:
            return
        if contact_steps is not None and ((g["pos"] >= contact_steps) if closes_up else (g["pos"] <= contact_steps)):
            g["pos"] = float(contact_steps)
            self.grip_block = contact_steps
            self.grip_load_now = C.GRIP_HELD_LOAD
            if self.grip_touch_since is None:
                self.grip_touch_since = now
            if now - self.grip_touch_since >= self.grip_load_ms / 1000:
                self.grip_active = False
                self.grip_state = proto.GRIP_GRIPPED
                self.grip_stop_pos = int(contact_steps)
                self.events.append(("gripped",))
            return
        if abs(g["pos"] - g["goal"]) < 1:
            self.grip_active = False
            self.grip_state = proto.GRIP_EMPTY       # fully closed, nothing gripped
            self.grip_stop_pos = int(g["pos"])
        elif now - self.grip_start > self.grip_timeout_ms / 1000:
            self.grip_active = False
            self.grip_state = proto.GRIP_TIMEOUT
            g["goal"] = g["pos"]

    def release_block(self):
        self.grip_block = None
        self.grip_load_now = C.GRIP_FREE_LOAD

    # ---- servo motion (what the HX-30HM does with a goal) ----
    def move_servos(self, dt):
        for sid, s in self.servo.items():
            d = s["goal"] - s["pos"]
            stepmax = s["speed"] * dt
            s["pos"] += max(-stepmax, min(stepmax, d))
            if sid == self.gripper_id and self.grip_block is not None:
                closes_up = C.GRIP_CLOSED_STEPS > C.GRIP_OPEN_STEPS
                if closes_up and s["pos"] > self.grip_block:
                    s["pos"] = float(self.grip_block)
                elif not closes_up and s["pos"] < self.grip_block:
                    s["pos"] = float(self.grip_block)

    CAP_OFF_TURNS = 2.5

    def _cap_servo_used(self, use):
        i = self._idx(self.cap["uncap"])
        return 0 <= i < len(use) and use[i]

    def cap_step(self, now, dt):
        """Uncapper turns at its speed; the lid comes off after CAP_OFF_TURNS (a 'try' every second)."""
        c = self.cap
        if c is None:
            return
        c["turned"] += abs(c["speed"]) * dt / 4096
        s = self.servo.get(c["uncap"])
        if s is not None:                           # the uncapper really turns (the field watches it for the cap)
            s["pos"] += c["speed"] * dt
            s["goal"] = s["pos"]
        self.cap_tries = int(now - c["start"])
        done = c["turned"] >= (self.CAP_OFF_TURNS if c["detect"] else c["cap_turns"])
        if done:
            self.cap_state = proto.CAP_LID_OFF if c["detect"] else proto.CAP_TURNS_DONE
            self.cap = None
        elif now - c["start"] >= c["timeout"]:
            self.cap_state, self.cap = proto.CAP_TIMEOUT, None

    def moving_mask(self):
        """Telem.armMoving: servos still more than 20 steps from their position goal (not spinning)."""
        mask = 0
        for i, sid in enumerate(self.arm_ids):
            s = self.servo.get(sid)
            if s and not s.get("spin") and abs(s["goal"] - s["pos"]) > 20:
                mask |= 1 << i
        return mask

    def steps_by_role(self):
        return {role: self.servo[sid]["pos"] for role, sid in C.SERVO_IDS.items()}

    # ---- loop(): drive part ----
    def drive(self, now, dt, raw_yaw):
        """raw_yaw: navX yaw in degrees (clockwise positive, like the navX)."""
        if now - self.last_message > C.CONTROLLER_LOST_AFTER:
            self.trans_vel = 0.0
            self.cmd_rot = 0.0
        if not self.imu_zeroed or (self.zero_yaw_cmd and not self.last_zero_yaw_cmd):
            self.zero_offset = raw_yaw
            self.heading_target = 0.0
            self.imu_zeroed = True
        self.last_zero_yaw_cmd = self.zero_yaw_cmd
        self.heading_corr = self.pid_straighten(raw_yaw)
        self.drive_train_set_speed(raw_yaw, self.heading_corr)
        for i in range(4):                           # ODrive VEL_RAMP input mode
            d = self.wheel_cmd[i] - self.wheel[i]
            m = C.WHEEL_RAMP * dt
            self.wheel[i] += max(-m, min(m, d))

    # ---- pidStraighten() ----
    def pid_straighten(self, raw_yaw):
        cy = raw_yaw - self.zero_offset
        if cy > 180:
            cy -= 360
        if cy < -180:
            cy += 360
        self.current_yaw = cy
        if self.trans_vel == 0 or self.cmd_rot != 0:
            self.heading_target = cy
        err = self.heading_target - cy
        if err > 180:
            err -= 360
        if err < -180:
            err += 360
        out = self.kp * err + self.kd * (err - self.past_error)
        self.past_error = err
        return out

    # ---- driveTrain_setSpeed() ----
    def drive_train_set_speed(self, raw_yaw, corr):
        a = self.trans_angle - (raw_yaw - self.zero_offset) * math.pi / 180
        v, r = self.trans_vel, self.cmd_rot
        tl = v * math.sin(a) - r - corr
        tr = v * math.cos(a) + r + corr
        bl = v * math.cos(a) - r - corr
        br = v * math.sin(a) + r + corr
        top = C.WHEEL_SPEED_MAX
        self.wheel_cmd = [max(-top, min(top, w)) for w in (-tr, tl, bl, -br)]   # TRodrv1, TLodrv2, BLodrv3, BRodrv4 setVelocity()

    def chassis_twist(self):
        """Ramped wheel speeds -> robot-frame velocity (forward m/s, left m/s, counter-clockwise rad/s).
        Inverse of the X-drive mixing above (rotation positive = clockwise, same sense as the navX yaw)."""
        tr, tl, bl, br = -self.wheel[0], self.wheel[1], self.wheel[2], -self.wheel[3]
        vs = (tl + br) / 2          # v * sin(a)
        vc = (tr + bl) / 2          # v * cos(a)
        rot = (tr + br - tl - bl) / 4
        k = math.pi * C.WHEEL_DIAMETER        # turns/s -> m/s at the wheel rim
        s = math.sqrt(0.5)
        fwd = (vc + vs) * s * k
        right = (vs - vc) * s * k
        cw = rot * k / C.WHEEL_RADIUS_FROM_CENTRE
        return fwd, -right, -cw

    # ---- sendTelemetry() ----
    def telemetry(self, now):
        if self.boot_time is None:
            self.boot_time = now
        gp = self.grip_stop_pos
        gi = self._idx(self.gripper_id)
        if gp != proto.GRIP_POS_UNKNOWN and gi >= 0 and self.start_mask >> gi & 1 and self.gripper_id in self.start_pos:
            gp -= self.start_pos[self.gripper_id]   # from the start, like the robot
        t = proto.TELEM_FMT.pack(
            *self.wheel, 0, 0, 0, 0, *([ODRIVE_CLOSED_LOOP] * 4),
            self.heading_target, self.current_yaw, self.heading_corr,
            max(0, self.arm_last_n) & 0xFFFF, self.rx_dropped, 0,
            1, 0, 0, 0, 0,                                 # CAN running, no errors
            self.grip_state, int(self.grip_load_now if self.grip_state in (proto.GRIP_CLOSING, proto.GRIP_GRIPPED)
                                 and self.grip_block is not None else C.GRIP_FREE_LOAD),
            int((now - self.boot_time) * 1000) & 0xFFFFFFFF, 1, 0, 0,
            gp if gp is not None else proto.GRIP_POS_UNKNOWN, 0, 0, self.moving_mask(), self.cap_state,
            min(self.cap_tries, 255))
        pkt = proto.encode_packet(self.tx_seq, [(proto.TELEM, t)])
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        return proto.frame(pkt)

    def step(self, now, dt, raw_yaw, contact_steps):
        self.drive(now, dt, raw_yaw)
        self.arm_apply(now)
        self.manual_link_check(now)
        self.cap_step(now, dt)
        self.move_servos(dt)
        self.grip_poll(now, contact_steps)
