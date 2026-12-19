"""Host a match on this computer: you drive with the Xbox controller, up to three others drive from their phones.

    py sim/host.py --team blue

It runs the field, opens one window with every team's operator view (2 x 2), starts your controller script, and serves
the phone page. Phones (with Tailscale on, signed in to the same account, or on the same Wi-Fi) open the address it prints,
pick a free team and get an Xbox pad on screen. For each phone the host runs its own copy of the controller script, which
reads that phone instead of an Xbox controller, so every robot behaves like the real one. Everyone watches this screen.

Everyone can drive around (the lobby). F9 starts the match: all robots go back to their start areas, the items drop again
and the same countdown runs for everyone.

The field runs on its own thread at LAN_RATE; the window draws the newest copy of it as fast as it can.

Keys: F9 new match, F10 retry your robot, F1-F4 retry the robot in that view (top left, top right, bottom left, bottom right),
F11 pause, F5 start your script again, F7 field text, F8 text panels. Closing the window ends it for everyone.
"""
import argparse
import ipaddress
import os
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import glfw

sys.path.insert(0, str(Path(__file__).resolve().parent))
import config as C                      # noqa: E402
from phones import Phones, button_labels  # noqa: E402
from screen import Screen               # noqa: E402
from sim import Simulation              # noqa: E402
from window import MESSAGE_TIME, Link, panels  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
SCRIPT = REPO / C.CONTROLLER_SCRIPT
PAD = Path(__file__).resolve().parent / "pad"
SCRIPT_LINES = 3            # lines of each team's script output under its view
SCRIPT_LINE_TIME = 15.0     # s a line stays there
SCRIPT_LINE_WIDTH = 90      # characters: longer lines are cut, so they stay in their own view
NOT_SCRIPT_OUTPUT = ("re_sdk::", "Rerun is disabled")   # what rerun says about the copies recording nothing
RETRY_KEYS = (glfw.KEY_F1, glfw.KEY_F2, glfw.KEY_F3, glfw.KEY_F4)


class Driver:
    """A controller script the host runs: yours (the Xbox controller) or a phone player's copy (its pad is the phone)."""

    def __init__(self, team, phone):
        self.team, self.phone = team, phone
        self.port = C.SCRIPT_PORT_FIRST + C.TEAMS.index(team) if phone else C.PORT
        self.link = Link(C.HOST, self.port, f"{team}'s script" if phone else "the controller")
        self.lines = deque(maxlen=SCRIPT_LINES)   # (when, text)
        self.tail = deque(maxlen=20)              # printed when a phone player's copy stops
        self.proc = None
        self.stopping = False

    def start(self):
        env = {**os.environ, "ROBOCON_SIM": "1", "ROBOCON_SIM_PORT": str(self.port), "PYTHONUNBUFFERED": "1",
               "PYTHONIOENCODING": "utf-8"}
        if self.phone:
            env.update(ROBOCON_RECORD="0", ROBOCON_PAD_PORT=str(C.PAD_PORT_FIRST + C.TEAMS.index(self.team)),
                       ROBOCON_PAD_RELEASED_AFTER=str(C.PAD_RELEASED_AFTER),
                       PYTHONPATH=os.pathsep.join([str(PAD)] + [p for p in [os.environ.get("PYTHONPATH")] if p]))
        self.proc = subprocess.Popen([sys.executable, "-u", str(SCRIPT)], cwd=REPO, env=env, stdin=subprocess.DEVNULL,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                     errors="replace")
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        print(f"[host] started {self.team}'s controller script" + (" (phone)" if self.phone else " (yours)"))

    def _read(self, proc):
        for line in proc.stdout:
            line = line.rstrip()
            if not line or any(s in line for s in NOT_SCRIPT_OUTPUT):
                continue
            self.lines.append((time.monotonic(), line))
            self.tail.append(line)
            if not self.phone:
                print(line)                   # your own script's output, as if you'd started it yourself
        if self.phone and proc.wait() != 0 and proc is self.proc and not self.stopping:
            print(f"[host] {self.team}'s script stopped (exit code {proc.returncode}). Its last lines:")
            for line in self.tail:
                print(f"         {line}")

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    @property
    def ready(self):
        return self.link.connected and (self.proc is None or self.running)

    def state(self):
        """What its script is doing, for the screen ("" = driving)."""
        if self.link.second_script:
            return "a 2nd copy of the script is running: close it"
        if self.ready:
            return ""
        if self.running:
            return "script starting"
        if self.proc is None:
            return "waiting for your script"
        return "script stopped" + ("" if self.phone else ": F5")

    def stop(self):
        self.stopping = True
        if self.running:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.link.close()


class Host:
    def __init__(self, sim, team, phones, run_script):
        self.sim, self.team, self.phones = sim, team, phones
        self.drivers = {team: Driver(team, phone=False)}
        self.paused = False
        robot = sim.robot[team]
        robot.new_player()
        robot.spawn(True)
        if run_script:
            self.drivers[team].start()

    @property
    def between_matches(self):
        return self.sim.game.phase in ("lobby", "ended")

    def start_match(self):
        self.paused = False
        for robot in self.sim.robots:
            robot.spawn(robot.team in self.drivers)
        self.sim.reset_match()

    def phone_took(self, team):
        robot = self.sim.robot[team]
        driver = self.drivers[team] = Driver(team, phone=True)
        driver.start()
        robot.new_player()
        if self.between_matches:
            robot.spawn(True)
        self.sim.say(f"{team} joined from a phone" + ("" if robot.active else ", plays from the next match"))

    def phone_left(self, team):
        driver = self.drivers.pop(team, None)
        if driver:
            driver.stop()
        robot = self.sim.robot[team]
        robot.slave.trans_vel = robot.slave.cmd_rot = 0.0
        self.sim.say(f"{team} left" + ("" if self.between_matches or not robot.active else ": the robot waits where it is"))
        if self.between_matches:
            robot.spawn(False)

    def step(self, frame):
        for kind, team in self.phones.poll():
            (self.phone_took if kind == "took" else self.phone_left)(team)
        for team, driver in self.drivers.items():
            for packet in driver.link.poll():
                self.sim.robot[team].slave.handle_packet(packet, self.sim.time)
        telemetry = self.sim.advance(frame, self.paused)
        for team, driver in self.drivers.items():
            driver.link.send(telemetry[team])
            if driver.phone:
                self.phones.tell(team, script="ready" if driver.ready else "starting" if driver.running else "stopped")

    def key(self, k, teams):
        if k == glfw.KEY_F9:
            self.start_match()
        elif k == glfw.KEY_F11:
            self.paused = not self.paused
            self.sim.say("paused by the host" if self.paused else "resumed")
        elif k in (glfw.KEY_F10, *RETRY_KEYS):
            robot = self.sim.robot[self.team if k == glfw.KEY_F10 else teams[RETRY_KEYS.index(k)]]
            if robot.active:
                robot.retry()
        elif k == glfw.KEY_F5:
            mine = self.drivers[self.team]
            if mine.running:
                self.sim.say("your script is still running (close it first)", self.team)
            else:
                mine.start()

    def view(self, team, show_hud, address):
        """(text_left, text_right, lines, middle) for screen.draw()."""
        robot, driver = self.sim.robot[team], self.drivers.get(team)
        now = time.monotonic()
        if driver is None:
            return "", "", "", f"{team}: free\nphones: {address}"
        if driver.phone:
            who = "phone" + ("" if self.phones.here(team) else " (gone)")
        else:
            who = "you (Xbox)"
        script = f"  {driver.state()}" if driver.state() else ""
        p = panels(self.sim, robot, driver.link.connected, self.paused)
        lines = [text for when, text in driver.lines if now - when < SCRIPT_LINE_TIME] + \
                [m for ts, m, t in self.sim.messages if t == team and self.sim.time - ts < MESSAGE_TIME]
        lines = "\n".join(line if len(line) <= SCRIPT_LINE_WIDTH else line[:SCRIPT_LINE_WIDTH - 3] + "..."
                          for line in lines[-5:])
        middle = "" if robot.active else "plays from the next match"
        if not show_hud:
            return team.upper(), who + script, lines, middle
        rows = (0, 1, 3, 4, 5)       # time, score, correct, wrong / unseparated, penalties
        left = "\n".join([team.upper()] + [p["left"][i] for i in rows] + p["robot_left"][:3])
        right = "\n".join([who + script] + [p["right"][i] for i in rows] + p["robot_right"][:3])
        return left, right, lines, middle

    def close(self):
        for driver in self.drivers.values():
            driver.stop()


def addresses():
    """[(address, what it is)] of this computer, Tailscale's (100.64.0.0/10) first."""
    tailscale = ipaddress.ip_network("100.64.0.0/10")
    found = sorted((ipaddress.ip_address(a) for a in set(socket.gethostbyname_ex(socket.gethostname())[2])),
                   key=lambda a: (a not in tailscale, a))
    return [(str(a), "over Tailscale" if a in tailscale else "on the same network") for a in found]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--team", choices=C.TEAMS, default=C.MY_TEAM, help="your own team (default: MY_TEAM in config.py)")
    ap.add_argument("--seed", type=int, default=None, help="fixed item layout (default: new each match)")
    ap.add_argument("--port", type=int, default=C.LAN_PORT, help="the phone page's port")
    ap.add_argument("--no-script", action="store_true",
                    help="don't start your controller script: start it yourself ($env:ROBOCON_SIM=1)")
    args = ap.parse_args()

    phone_teams = [t for t in C.TEAMS if t != args.team]
    try:
        phones = Phones(phone_teams, button_labels(SCRIPT), args.port)
    except OSError as e:
        raise SystemExit(f"can't serve the phone page on port {args.port}: is another sim/host.py still running? ({e})")
    found = addresses()
    print("[host] phones open one of these:")
    for address, kind in found:
        print(f"         http://{address}:{args.port}     ({kind})")
    address = f"http://{found[0][0]}:{args.port}" if found else f"port {args.port}"

    sim = Simulation(seed=args.seed, teams=C.TEAMS, lobby=True)
    host = Host(sim, args.team, phones, run_script=not args.no_script)
    show = {"hud": C.SHOW_HUD, "labels": False}   # field text in four views costs ~10 ms a frame: F7
    keys = []                 # from the window, for the field's thread
    shown = {}                # the newest field and text, for the window
    lock, done = threading.Lock(), threading.Event()

    def run_field():
        last = time.perf_counter()
        while not done.is_set():
            now = time.perf_counter()
            frame, last = min(now - last, 0.05), now     # running behind: slow motion instead of a jump
            with lock:
                while keys:
                    host.key(keys.pop(0), C.TEAMS)
                host.step(frame)
                game = sim.game
                top = f"lobby: {len(host.drivers)} playing, F9 starts the match" if game.phase == "lobby" \
                    else game.countdown_text()
                everyone = [m for ts, m, t in sim.messages if t is None and sim.time - ts < MESSAGE_TIME][-3:]
                shown.update(qpos=sim.d.qpos.copy(), views={t: host.view(t, show["hud"], address) for t in C.TEAMS},
                             top=top, bottom="\n".join(everyone))
            time.sleep(max(0.0, 1 / C.LAN_RATE - (time.perf_counter() - now)))

    field = threading.Thread(target=run_field, daemon=True)
    screen = Screen(sim.m, C.TEAMS, f"Robocon sim: phones open {address}   |   F9 start match   F10 retry   "
                                    "F1-F4 retry that view   F11 pause   F5 start your script   F7 / F8 text")
    field.start()
    try:
        while not screen.closed and field.is_alive():
            now = time.perf_counter()
            for k in screen.pressed():
                if k == glfw.KEY_F8:
                    show["hud"] = not show["hud"]
                elif k == glfw.KEY_F7:
                    show["labels"] = not show["labels"]
                else:
                    with lock:
                        keys.append(k)
            with lock:
                frame = dict(shown)
            if frame:
                screen.draw(frame["qpos"], frame["views"], frame["top"], frame["bottom"], show["labels"])
            time.sleep(max(0.0, 1 / C.LAN_RATE - (time.perf_counter() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        done.set()
        field.join(2)
        host.close()
        screen.close()
    print("[host] closed")


if __name__ == "__main__":
    main()
