"""Robocon 2026 driving simulator: stands in for pc_master + robot_slave.

    py sim/run.py                       (opens the field, waits for the controller script)
    $env:ROBOCON_SIM=1; py src/esp32_controller_armSeqTest.py

Keys (in the sim window): F9 new match, F10 retry (robot back to start, clock runs), F11 pause.
Cameras: [ and ] cycle operator view / top / chase / arm close-up; Esc = free mouse camera.
"""
import argparse
import socket
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import config as C          # noqa: E402
from sim import Simulation  # noqa: E402
from slave import proto     # noqa: E402
import world                # noqa: E402

KEY_F9, KEY_F10, KEY_F11 = 298, 299, 300


class Link:
    """TCP server the controller script connects to (pyserial socket:// in place of COM9). One client at a time;
    a new connection replaces the old one, like re-plugging the USB."""

    def __init__(self, host, port):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(1)
        self.srv.setblocking(False)
        self.conn = None
        self.reader = proto.FrameReader()
        print(f"[sim] waiting for the controller on {host}:{port} (set ROBOCON_SIM=1 before starting it)")

    def poll(self):
        try:
            c, addr = self.srv.accept()
            if self.conn:
                self.conn.close()
            c.setblocking(False)
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.conn, self.reader = c, proto.FrameReader()
            print(f"[sim] controller connected from {addr[0]}:{addr[1]}")
        except BlockingIOError:
            pass
        if not self.conn:
            return []
        data = b""
        while True:
            try:
                chunk = self.conn.recv(65536)
            except BlockingIOError:
                break
            except OSError:
                chunk = b""
            if not chunk:
                print("[sim] controller disconnected")
                self.conn.close()
                self.conn = None
                break
            data += chunk
        return list(self.reader.feed(data)) if data else []

    def send(self, frames):
        if not self.conn or not frames:
            return
        try:
            self.conn.sendall(b"".join(frames))
        except (BlockingIOError, OSError):
            pass   # a slow reader just misses telemetry, like a lost radio packet

    @property
    def connected(self):
        return self.conn is not None


def hud(sim, link, paused):
    g = sim.game
    s = g.final if g.phase == "ended" else g.score
    tl = g.time_left()
    mult = f"  (x{s['sets'] + 1})" if s["sets"] else ""
    left = "\n".join(["TIME", "SCORE", "SETS", "correct", "wrong / unseparated", "penalties", "", "controller"])
    pen = []
    if g.false_start:
        pen.append(f"false start -{C.FALSE_START_PENALTY}")
    if g.dumped:
        pen.append(f"dumping -{C.DUMPING_PENALTY}")
    corr = "  ".join(f"{c[:4]} {s['correct'][c]}" for c in C.CATEGORIES)
    right = "\n".join([f"{int(tl // 60)}:{tl % 60:04.1f}" + ("  PAUSED" if paused else "") +
                       ("  MATCH OVER" if g.phase == "ended" else ""),
                       f"{s['total']}{mult}", str(s["sets"]), corr, f"{s['wrong']} / {s['unseparated']}",
                       ", ".join(pen) or "none", "",
                       "connected" if link.connected and sim.time - sim.slave.last_message < 1 else "NOT CONNECTED"])
    sl = sim.slave
    grip = proto.GRIP_STATES.get(sl.grip_state, sl.grip_state)
    held = sim.held.label if sim.held else "-"
    basket = ", ".join(it.label for it in reversed(sim.basket)) or "empty"
    tr_l = "\n".join(["gripper", "holding", "uncapper", "basket (top first)", "yaw", "speed"])
    unc = sim.in_uncapper.label if sim.in_uncapper else "-"
    v = (sim.d.qvel[sim.j["rx"][1]] ** 2 + sim.d.qvel[sim.j["ry"][1]] ** 2) ** 0.5
    tr_r = "\n".join([grip, held, unc, basket[:60], f"{sl.current_yaw:+.1f} deg", f"{v:.2f} m/s"])
    msgs = [t for (ts, t) in sim.messages if sim.time - ts < 4.0][-4:]
    texts = [
        (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, left, right),
        (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPRIGHT, tr_l, tr_r),
        (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
         "F9 new match   F10 retry   F11 pause   [ ] cameras   Esc free camera", ""),
    ]
    if msgs:
        texts.append((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT, "\n".join(msgs), ""))
    cd = g.countdown_text()
    if cd:
        texts.append((mujoco.mjtFont.mjFONT_BIG, mujoco.mjtGridPos.mjGRID_TOP, cd, ""))
    return texts


def add_field_labels(scn):
    """Text on the field (categories, start areas). user_scn keeps them across frames."""
    for x, y, z, text in world.field_labels():
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.005, 0, 0]), np.array([x, y, z]),
                            np.eye(3).flatten(), np.array([1, 1, 1, 0], dtype=np.float32))
        g.label = text
        scn.ngeom += 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=None, help="fixed item layout (default: new each match)")
    ap.add_argument("--port", type=int, default=C.PORT)
    args = ap.parse_args()

    sim = Simulation(seed=args.seed)
    link = Link(C.HOST, args.port)
    keys = {"restart": False, "retry": False, "pause": False}
    paused = False

    def on_key(k):
        if k == KEY_F9:
            keys["restart"] = True
        elif k == KEY_F10:
            keys["retry"] = True
        elif k == KEY_F11:
            keys["pause"] = True

    with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=on_key,
                                      show_left_ui=False, show_right_ui=False) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        viewer.cam.fixedcamid = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_CAMERA, "operator")
        with viewer.lock():
            add_field_labels(viewer.user_scn)
        last = time.perf_counter()
        while viewer.is_running():
            now = time.perf_counter()
            frame, last = min(now - last, 0.05), now     # running behind: slow motion instead of a jump
            with viewer.lock():
                if keys["restart"]:
                    keys["restart"] = False
                    sim.reset_match()
                if keys["retry"]:
                    keys["retry"] = False
                    sim.retry()
                if keys["pause"]:
                    keys["pause"] = False
                    paused = not paused
                    sim.say("paused (practice only, F11 to go on)" if paused else "resumed")
                for pkt in link.poll():
                    sim.slave.handle_packet(pkt, sim.time)
                link.send(sim.advance(frame, paused))
                texts = hud(sim, link, paused)
            viewer.set_texts(texts)   # not under viewer.lock(): it waits for the render thread, which needs the lock
            viewer.sync()
            time.sleep(max(0.0, 1 / 120 - (time.perf_counter() - now)))


if __name__ == "__main__":
    main()
