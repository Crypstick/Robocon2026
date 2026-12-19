"""Robocon 2026 driving simulator: stands in for pc_master + robot_slave.

    py sim/run.py                       (opens the field, waits for the controller script)
    $env:ROBOCON_SIM=1; py src/esp32_controller_armSeqTest.py

Keys (in the sim window): F9 new match, F10 retry (robot back to start, clock runs), F11 pause.
Cameras: [ and ] cycle operator view / top / chase / arm close-up; Esc = free mouse camera.
Several players (you on the Xbox controller, the others on their phones): sim/host.py.
"""
import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

sys.path.insert(0, str(Path(__file__).resolve().parent))
import config as C          # noqa: E402
from sim import Simulation  # noqa: E402
from window import (KEY_F7, KEY_F8, KEY_F9, KEY_F10, KEY_F11, Link, add_field_labels, panels,   # noqa: E402
                    texts)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=None, help="fixed item layout (default: new each match)")
    ap.add_argument("--port", type=int, default=C.PORT)
    args = ap.parse_args()

    sim = Simulation(seed=args.seed)
    robot = sim.robots[0]
    link = Link(C.HOST, args.port)
    keys = {"restart": False, "retry": False, "pause": False, "labels": False}
    show = {"hud": C.SHOW_HUD, "labels": C.SHOW_FIELD_LABELS}
    paused = False

    def on_key(k):
        if k == KEY_F9:
            keys["restart"] = True
        elif k == KEY_F10:
            keys["retry"] = True
        elif k == KEY_F11:
            keys["pause"] = True
        elif k == KEY_F8:
            show["hud"] = not show["hud"]
        elif k == KEY_F7:
            keys["labels"] = True

    with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=on_key,
                                      show_left_ui=False, show_right_ui=False) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        viewer.cam.fixedcamid = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_CAMERA, "operator")
        if show["labels"]:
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
                    robot.retry()
                if keys["pause"]:
                    keys["pause"] = False
                    paused = not paused
                    sim.say("paused (practice only, F11 to go on)" if paused else "resumed")
                for pkt in link.poll():
                    robot.slave.handle_packet(pkt, sim.time)
                link.send(sim.advance(frame, paused)[robot.team])
                if keys["labels"]:
                    keys["labels"] = False
                    show["labels"] = not show["labels"]
                    viewer.user_scn.ngeom = 0          # user_scn only holds the field labels
                    if show["labels"]:
                        add_field_labels(viewer.user_scn)
                p = panels(sim, robot, link.connected, paused)
            viewer.set_texts(texts(p, show["hud"]))   # not under viewer.lock(): it waits for the render thread, which needs the lock
            viewer.sync()
            time.sleep(max(0.0, 1 / 120 - (time.perf_counter() - now)))


if __name__ == "__main__":
    main()
