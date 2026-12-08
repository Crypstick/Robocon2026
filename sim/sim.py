"""Physics + robot + items: drives the chassis from the ported robot_slave, moves the arm, and does the simplified
pick (snap to the jaws), uncap (servo 22 / dwell at the funnel) and basket logic."""
import math
import random

import mujoco
import numpy as np

import config as C
import kin
import world
from game import Game
from slave import RobotSlave


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2])


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_axis(axis, ang):
    s = math.sin(ang / 2)
    return np.array([math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s])


class Item:
    def __init__(self, m, name, kind):
        self.name, self.kind = name, kind
        self.spec = C.ITEMS[kind]
        self.category = self.spec["category"]
        self.bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
        jid = m.body_jntadr[self.bid]
        self.qadr, self.dadr = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
        self.geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == self.bid]
        self.main = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name + "_g")
        self.cap_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name + "_cap")
        self.lid_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name + "_lid")
        self.contype = {g: (m.geom_contype[g], m.geom_conaffinity[g]) for g in self.geoms}
        self.rgba = {g: m.geom_rgba[g].copy() for g in self.geoms}
        self.rbound = float(m.geom_rbound[self.main])
        self.pooled = bool(self.spec.get("pooled"))
        self.state = "parked" if self.pooled else "free"
        self.capped = bool(self.spec.get("capped"))
        self.lidded = bool(self.spec.get("lidded"))
        self.rel_quat = np.array([1.0, 0, 0, 0])

    @property
    def label(self):
        base = {"bottle_500": "500ml bottle", "bottle_2000": "2L bottle", "cup": "paper cup", "block": "wood block",
                "sd_case": "SD case (battery)", "battery_adapter": "battery adapter", "cap": "cap"}[self.kind]
        if self.capped:
            base += " +cap"
        if self.lidded:
            base += " +lid"
        return base


class Simulation:
    def __init__(self, seed=None):
        self.m = mujoco.MjModel.from_xml_string(world.build_xml())
        self.d = mujoco.MjData(self.m)
        m = self.m
        jn = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        self.j = {n: (m.jnt_qposadr[jn(n)], m.jnt_dofadr[jn(n)]) for n in
                  ("rx", "ry", "ryaw", "j_shoulder", "j_elbow", "j_wrist", "j_roll", "j_jaw_l", "j_jaw_r", "j_uncapper")}
        self.robot_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot")
        self.grip_sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "grip")
        self.basket_sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "basket_site")
        self.funnel_sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "funnel_site")
        self.look_mocap = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "look")]
        self.start = world.start_pose()
        self.items = [Item(m, n, k) for n, k in world.item_specs()]
        self.bins = world.bins()
        self.slave = RobotSlave()
        self.time = 0.0
        self.messages = []           # (time, text) shown on screen for a few seconds
        self.game = Game(self)
        self.next_slave = 0.0
        self.next_telem = 0.0
        self.held = None
        self.in_uncapper = None       # 500 ml bottle clamped in the uncapper
        self.basket = []
        self.candidate = None
        self.uncap_dwell = 0.0
        self.uncap_turned = 0.0
        self.last_uncapper_pos = None
        self.rng = random.Random(seed)
        self.reset_match()

    # ---------------- match control ----------------
    def say(self, text):
        self.messages.append((self.time, text))
        print(f"[sim] {text}")

    def reset_match(self):
        mujoco.mj_resetData(self.m, self.d)
        self.held, self.basket, self.candidate, self.in_uncapper = None, [], None, None
        self.uncap_dwell = self.uncap_turned = 0.0
        sl = self.slave
        sl.reset_drive()
        for role, sid in C.SERVO_IDS.items():
            sl.servo[sid].update(pos=float(C.HOME_STEPS[role]), goal=float(C.HOME_STEPS[role]))
        sl.grip_active, sl.grip_state, sl.pending = False, 0, None
        sl.release_block()
        sl.grip_stop_pos = -32768
        for it in self.items:
            it.capped = bool(it.spec.get("capped"))
            it.lidded = bool(it.spec.get("lidded"))
            it.state = "parked" if it.pooled else "free"
            self._collide(it, True)
            for g in it.geoms:
                self.m.geom_rgba[g] = it.rgba[g]
        self.d.qpos[self.j["ryaw"][0]] = self.start[2]
        self._scatter()
        for i, it in enumerate(it for it in self.items if it.pooled):
            self._park(it, i)
        self._set_arm()
        mujoco.mj_forward(self.m, self.d)
        self.game.reset()
        self.say("new match: items dropped, countdown follows")

    def retry(self):
        """Rule 4-6-1: robot back to its start area, the clock keeps running. A held item is dropped where it is."""
        if self.held:
            self._release(force_free=True)
        for n in ("rx", "ry", "ryaw"):
            self.d.qpos[self.j[n][0]] = self.start[2] if n == "ryaw" else 0
            self.d.qvel[self.j[n][1]] = 0
        self.say("RETRY: robot back in its start area")

    def _scatter(self):
        placed = []
        frame = C.DROP_FRAME / 2 - 0.05
        for it in self.items:
            if it.pooled:
                continue
            r = it.spec["size"][0] if it.spec["shape"] == "cylinder" else max(it.spec["size"][:2])
            for _ in range(400):
                x, y = self.rng.uniform(-frame, frame), self.rng.uniform(-frame, frame)
                if all((x - px) ** 2 + (y - py) ** 2 > (r + pr + 0.01) ** 2 for px, py, pr in placed):
                    break
            q = quat_axis((0, 0, 1), self.rng.uniform(0, 2 * math.pi))
            s = it.spec["size"]
            if it.spec["shape"] == "cylinder":
                upright = self.rng.random() < {"bottle_500": 0.5, "bottle_2000": 0.6, "cup": 0.7}.get(it.kind, 0.5)
                if upright:
                    z = s[1] + 0.02
                else:
                    q = quat_mul(q, quat_axis((1, 0, 0), math.pi / 2))
                    z = s[0] + 0.01
                    r = max(r, s[1])
            else:
                z = s[2] + 0.005
            placed.append((x, y, r))
            a = it.qadr
            self.d.qpos[a:a + 3] = (x, y, z)
            self.d.qpos[a + 3:a + 7] = q
            self.d.qvel[it.dadr:it.dadr + 6] = 0

    def _park(self, it, i):
        it.state = "parked"
        self._collide(it, True)
        a = it.qadr
        self.d.qpos[a:a + 3] = (12 + 0.2 * i, 12, -C.FIELD_RAISE + 0.02)
        self.d.qpos[a + 3:a + 7] = (1, 0, 0, 0)
        self.d.qvel[it.dadr:it.dadr + 6] = 0

    def _collide(self, it, on):
        for g in it.geoms:
            ct, ca = it.contype[g] if on else (0, 0)
            self.m.geom_contype[g], self.m.geom_conaffinity[g] = ct, ca

    # ---------------- per step ----------------
    def raw_yaw(self):
        """navX yaw (deg, clockwise positive) from the chassis hinge."""
        deg = -math.degrees(self.d.qpos[self.j["ryaw"][0]])
        return (deg + 180) % 360 - 180

    def robot_yaw_world(self):
        return self.d.qpos[self.j["ryaw"][0]]

    def _apply_drive(self):
        fwd, left, ccw = self.slave.chassis_twist()
        psi = self.robot_yaw_world()
        c, s = math.cos(psi), math.sin(psi)
        vdes = np.array([fwd * c - left * s, fwd * s + left * c])
        v = np.array([self.d.qvel[self.j["rx"][1]], self.d.qvel[self.j["ry"][1]]])
        fmax = C.TRACTION_MU * C.ROBOT_MASS * 9.81
        f = C.ROBOT_MASS / C.DRIVE_TAU * (vdes - v)
        n = np.linalg.norm(f)
        if n > fmax:
            f *= fmax / n
        inertia = 0.6
        tmax = fmax * C.WHEEL_RADIUS_FROM_CENTRE
        tq = inertia / C.DRIVE_TAU * (ccw - self.d.qvel[self.j["ryaw"][1]])
        self.d.qfrc_applied[:] = 0
        self.d.qfrc_applied[self.j["rx"][1]] = f[0]
        self.d.qfrc_applied[self.j["ry"][1]] = f[1]
        self.d.qfrc_applied[self.j["ryaw"][1]] = max(-tmax, min(tmax, tq))

    def _set_arm(self):
        steps = self.slave.steps_by_role()
        a = kin.joint_angles(steps)
        gap = kin.jaw_gap(steps["gripper"])
        vals = {"j_shoulder": a["shoulder"], "j_elbow": a["elbow"], "j_wrist": a["wrist"], "j_roll": a["roll"],
                "j_jaw_l": gap / 2, "j_jaw_r": gap / 2, "j_uncapper": steps["uncapper"] * C.STEP}
        for n, v in vals.items():
            q, dof = self.j[n]
            self.d.qpos[q] = v
            self.d.qvel[dof] = 0

    def _grip_frame(self):
        p = self.d.site_xpos[self.grip_sid].copy()
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, self.d.site_xmat[self.grip_sid])
        return p, q

    def _robot_quat(self):
        return quat_axis((0, 0, 1), self.robot_yaw_world())

    def _place_kinematic(self):
        if self.held:
            p, q = self._grip_frame()
            a = self.held.qadr
            self.d.qpos[a:a + 3] = p
            self.d.qpos[a + 3:a + 7] = quat_mul(q, self.held.rel_quat)
            self.d.qvel[self.held.dadr:self.held.dadr + 6] = 0
        if self.in_uncapper:
            it = self.in_uncapper
            f = self.d.site_xpos[self.funnel_sid]
            half = it.spec["size"][1]
            a = it.qadr
            # upside down, the cap (0.018 tall above the body) sitting 25 mm deep in the funnel
            self.d.qpos[a:a + 3] = (f[0], f[1], f[2] + half + 0.018 - 0.025)
            self.d.qpos[a + 3:a + 7] = quat_mul(self._robot_quat(), quat_axis((1, 0, 0), math.pi))
            self.d.qvel[it.dadr:it.dadr + 6] = 0
        if self.basket:
            rq = self._robot_quat()
            for it in self.basket:
                a = it.qadr
                self.d.qpos[a:a + 3] = self._slot_pos(it.slot)
                self.d.qpos[a + 3:a + 7] = quat_mul(rq, quat_axis((1, 0, 0), math.pi / 2)) \
                    if it.spec["shape"] == "cylinder" and it.spec["size"][1] > 0.04 else rq
                self.d.qvel[it.dadr:it.dadr + 6] = 0

    # ---------------- basket slots ----------------
    def _slot_pos(self, k):
        """World position of basket slot k: a grid of BASKET_GRID x BASKET_GRID per layer, layers stacked."""
        b = self.d.site_xpos[self.basket_sid]
        g = C.BASKET_GRID
        per = g * g
        pitch = (C.BASKET_SIZE[0] - 0.03) / max(1, g - 1) if g > 1 else 0.0
        dx = ((k % per) // g - (g - 1) / 2) * pitch
        dy = ((k % per) % g - (g - 1) / 2) * pitch
        dz = -C.BASKET_SIZE[2] + 0.03 + 0.03 * (k // per)
        psi = self.robot_yaw_world()
        c, s = math.cos(psi), math.sin(psi)
        return np.array((b[0] + dx * c - dy * s, b[1] + dx * s + dy * c, b[2] + dz))

    def _over_basket(self, gp):
        b = self.d.site_xpos[self.basket_sid]
        return self._horizontal(gp, b) < C.BASKET_TOLERANCE and gp[2] < b[2] + C.BASKET_REACH_ABOVE

    def _free_slot_near(self, gp):
        used = {it.slot for it in self.basket}
        per = C.BASKET_GRID ** 2
        for layer in range(8):
            free = [k for k in range(layer * per, (layer + 1) * per) if k not in used]
            if free:
                return min(free, key=lambda k: self._horizontal(gp, self._slot_pos(k)))
        return len(used)

    def _basket_item_near(self, gp):
        """The item the jaws are over: nearest slot (horizontally), the top one of a stack."""
        return min(self.basket, key=lambda it: (round(self._horizontal(gp, self._slot_pos(it.slot)), 3),
                                                -it.slot))

    # ---------------- gripping ----------------
    def _horizontal(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _find_candidate(self):
        if self.held is not None or not self.slave.grip_active:
            return None
        gp, _ = self._grip_frame()
        gap = kin.jaw_gap(self.slave.servo[self.slave.gripper_id]["pos"])
        if self.in_uncapper is not None and self._at_funnel(gp):
            return self.in_uncapper
        if self.basket and self._over_basket(gp):
            return self._basket_item_near(gp)
        best, bestd = None, 1e9
        for it in self.items:
            if it.state != "free" or it.spec["grip"] > gap + 0.002 or self.game.where(it)[0] != "field":
                continue
            p = self.d.xpos[it.bid]
            dist = float(np.linalg.norm(p - gp))
            if dist < 0.8 * it.rbound + C.GRIP_REACH and dist < bestd:
                best, bestd = it, dist
        return best

    def _attach(self, it):
        from_uncapper = it is self.in_uncapper
        if from_uncapper:
            self.in_uncapper = None
        if it in self.basket:
            self.basket.remove(it)
            it.rel_quat = quat_axis((0, 1, 0), -math.pi / 2)   # upright under the jaws (its z = against the jaws' x)
        else:
            _, gq = self._grip_frame()
            iq = self.d.qpos[it.qadr + 3:it.qadr + 7].copy()
            it.rel_quat = quat_mul(quat_conj(gq), iq)
        it.state = "held"
        self._collide(it, False)
        self.held = it
        if not from_uncapper:
            self.uncap_dwell = self.uncap_turned = 0.0
        self.say(f"gripped: {it.label}" + (" (out of the uncapper)" if from_uncapper else ""))

    def _at_funnel(self, gp):
        f = self.d.site_xpos[self.funnel_sid]
        return self._horizontal(gp, f) < C.FUNNEL_TOLERANCE and gp[2] < f[2] + 0.35

    def _release(self, force_free=False):
        it, self.held = self.held, None
        gp, _ = self._grip_frame()
        if not force_free and it.kind == "bottle_500" and self.in_uncapper is None and self._at_funnel(gp):
            it.state = "uncapper"          # the clamp holds it by the cap, hanging cap-down in the funnel
            self.in_uncapper = it
            self.say(f"clamped in the uncapper: {it.label}" + ("" if it.capped else " (already uncapped)"))
            return
        if not force_free and self._over_basket(gp):
            it.state = "basket"
            it.slot = self._free_slot_near(gp)
            self.basket.append(it)
            self.say(f"into the basket: {it.label}  ({len(self.basket)} in basket)")
            return
        it.state = "free"
        self._collide(it, True)
        self.d.qvel[it.dadr:it.dadr + 6] = 0
        self.say(f"released: {it.label}")

    def _check_uncap(self, dt):
        """A capped bottle clamped in the uncapper, or held lined up over the funnel, loses its cap once servo 22
        has turned UNCAP_TURNS (or after UNCAP_AUTO_DWELL there)."""
        it = self.in_uncapper or self.held
        upos = self.slave.servo[C.SERVO_IDS["uncapper"]]["pos"]
        turned = 0.0 if self.last_uncapper_pos is None else abs(upos - self.last_uncapper_pos)
        self.last_uncapper_pos = upos
        if it is None or not it.capped:
            return
        if it is not self.in_uncapper:
            gp, _ = self._grip_frame()
            if not self._at_funnel(gp):
                self.uncap_dwell = self.uncap_turned = 0.0
                return
        self.uncap_dwell += dt
        self.uncap_turned += turned
        by_servo = self.uncap_turned >= C.UNCAP_TURNS * 4096
        by_dwell = C.UNCAP_AUTO_DWELL is not None and self.uncap_dwell >= C.UNCAP_AUTO_DWELL
        if by_servo or by_dwell:
            it.capped = False
            self.m.geom_rgba[it.cap_geom][3] = 0
            self.m.geom_contype[it.cap_geom] = self.m.geom_conaffinity[it.cap_geom] = 0
            cap = next((c for c in self.items if c.pooled and c.state == "parked"), None)
            if cap is not None:
                cap.state = "basket"
                cap.slot = self._free_slot_near(self.d.site_xpos[self.basket_sid])
                self._collide(cap, False)
                self.basket.append(cap)
            self.say("uncapped: cap dropped into the basket")

    # ---------------- main advance ----------------
    def advance(self, frame_dt, paused=False):
        """Run physics for frame_dt seconds of sim time. Returns telemetry frames to send."""
        out = []
        if paused:
            return out
        n = max(1, round(frame_dt / C.PHYSICS_DT))
        for _ in range(n):
            if self.time >= self.next_slave:
                self.next_slave += C.SLAVE_PERIOD
                self.candidate = self._find_candidate()
                contact = kin.steps_for_gap(self.candidate.spec["grip"]) if self.candidate else None
                self.slave.step(self.time, C.SLAVE_PERIOD, self.raw_yaw(), contact)
                for ev in self.slave.events:
                    if ev[0] == "gripped" and self.candidate is not None and self.held is None:
                        self._attach(self.candidate)
                self.slave.events.clear()
                if self.held is not None and self.slave.grip_block is None:
                    self._release()
                self._check_uncap(C.SLAVE_PERIOD)
                self.game.update(self.time, self.slave)
            if self.time >= self.next_telem:
                self.next_telem += C.TELEM_PERIOD
                out.append(self.slave.telemetry(self.time))
            self._apply_drive()
            self._set_arm()
            mujoco.mj_step(self.m, self.d)
            self._place_kinematic()
            self.time += C.PHYSICS_DT
        self._aim_operator()
        return out

    def _aim_operator(self):
        """The operator camera turns to follow the robot (aimed a little towards the field centre), like eyes."""
        r = self.d.xpos[self.robot_bid]
        goal = np.array([r[0] * (1 - C.OPERATOR_LEAD), r[1] * (1 - C.OPERATOR_LEAD), 0.1])
        cur = self.d.mocap_pos[self.look_mocap]
        cur += (goal - cur) * 0.15     # smoothed, so the view does not jerk
