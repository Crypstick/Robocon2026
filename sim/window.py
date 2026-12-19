"""What the simulator windows share (run.py, host.py): the controller script's connection and the text on the screen."""
import socket
import time

import mujoco
import numpy as np

import config as C
import world
from slave import proto

KEY_F7, KEY_F8, KEY_F9, KEY_F10, KEY_F11 = 296, 297, 298, 299, 300
KEYS_HELP = "F7 field text   F8 this text   F9 new match   F10 retry   F11 pause   [ ] cameras   Esc free camera"
MESSAGE_TIME = 4.0     # s a message stays on the screen
LINK_TAKEOVER_AFTER = 1.0   # s the connected script must have been silent before another one may take its place


class Link:
    """TCP server the controller script connects to (pyserial socket:// in place of COM9). One client at a time:
    a new connection replaces one that has gone quiet (like re-plugging the USB), and is turned away while the
    connected script is still talking (a second copy of the script would otherwise swap with it every few seconds,
    both running every press)."""

    def __init__(self, host, port, who="the controller"):
        self.who = who
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(1)
        self.srv.setblocking(False)
        self.conn = None
        self.reader = proto.FrameReader()
        self.last_data = 0.0
        self.turned_away = -1e9      # when a second script last tried to connect
        print(f"[sim] waiting for {who} on {host}:{port}" + (" (set ROBOCON_SIM=1 before starting it)" if who == "the controller" else ""))

    def poll(self):
        now = time.monotonic()
        try:
            c, addr = self.srv.accept()
            if self.conn and now - self.last_data < LINK_TAKEOVER_AFTER:
                c.close()
                if now - self.turned_away > 10:
                    print(f"[sim] a second controller script tried to connect as {self.who}: two copies running? "
                          "close one (turned it away)")
                self.turned_away = now
            else:
                if self.conn:
                    self.conn.close()
                c.setblocking(False)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.conn, self.reader, self.last_data = c, proto.FrameReader(), now
                print(f"[sim] {self.who} connected from {addr[0]}:{addr[1]}")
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
                print(f"[sim] {self.who} disconnected")
                self.conn.close()
                self.conn = None
                break
            data += chunk
        if data:
            self.last_data = now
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

    @property
    def second_script(self):
        """A second copy of the script has been trying to connect (in the last few seconds)."""
        return time.monotonic() - self.turned_away < 5.0

    def close(self):
        if self.conn:
            self.conn.close()
            self.conn = None
        self.srv.close()


def panels(sim, robot, connected, paused):
    """The text for one robot's player, as plain strings."""
    g = sim.game
    s = g.scores.get(robot.team) or g._empty()
    tl = g.time_left()
    mult = f"  (x{s['sets'] + 1})" if s["sets"] else ""
    left = ["TIME", "SCORE", "SETS", "correct", "wrong / unseparated", "penalties", "", "controller"]
    pen = []
    if robot.team in g.false_start:
        pen.append(f"false start -{C.FALSE_START_PENALTY}")
    if robot.team in g.dumped:
        pen.append(f"dumping -{C.DUMPING_PENALTY}")
    corr = "  ".join(f"{c[:4]} {s['correct'][c]}" for c in C.CATEGORIES)
    right = [f"{int(tl // 60)}:{tl % 60:04.1f}" + ("  PAUSED" if paused else "") +
             ("  MATCH OVER" if g.phase == "ended" else ""),
             f"{s['total']}{mult}", str(s["sets"]), corr, f"{s['wrong']} / {s['unseparated']}",
             ", ".join(pen) or "none", "",
             "connected" if connected and sim.time - robot.slave.last_message < 1 else "NOT CONNECTED"]
    sl = robot.slave
    basket = ", ".join(it.label for it in reversed(robot.basket)) or "empty"
    v = (sim.d.qvel[robot.j["rx"][1]] ** 2 + sim.d.qvel[robot.j["ry"][1]] ** 2) ** 0.5
    return {"left": left, "right": right,
            "robot_left": ["gripper", "holding", "uncapper", "basket (top first)", "yaw", "speed"],
            "robot_right": [str(proto.GRIP_STATES.get(sl.grip_state, sl.grip_state)),
                            robot.held.label if robot.held else "-",
                            robot.in_uncapper.label if robot.in_uncapper else "-", basket[:60],
                            f"{sl.current_yaw:+.1f} deg", f"{v:.2f} m/s"],
            "messages": [t for ts, t, team in sim.messages
                         if sim.time - ts < MESSAGE_TIME and team in (None, robot.team)][-4:],
            "countdown": g.countdown_text()}


def texts(p, show_hud, keys_help=KEYS_HELP):
    """panels() -> what viewer.set_texts() wants. The countdown and messages always show."""
    font, pos = mujoco.mjtFont, mujoco.mjtGridPos
    out = []
    if show_hud:
        out += [(font.mjFONT_NORMAL, pos.mjGRID_TOPLEFT, "\n".join(p["left"]), "\n".join(p["right"])),
                (font.mjFONT_NORMAL, pos.mjGRID_TOPRIGHT, "\n".join(p["robot_left"]), "\n".join(p["robot_right"])),
                (font.mjFONT_NORMAL, pos.mjGRID_BOTTOMLEFT, keys_help, "")]
    if p["messages"]:
        out.append((font.mjFONT_NORMAL, pos.mjGRID_BOTTOMRIGHT, "\n".join(p["messages"]), ""))
    if p["countdown"]:
        out.append((font.mjFONT_BIG, pos.mjGRID_TOP, p["countdown"], ""))
    return out


def add_field_labels(scn, my_team=None):
    """Text on the field (categories, start areas). user_scn keeps them across frames."""
    for x, y, z, text in world.field_labels(my_team):
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.005, 0, 0]), np.array([x, y, z]),
                            np.eye(3).flatten(), np.array([1, 1, 1, 0], dtype=np.float32))
        g.label = text
        scn.ngeom += 1
