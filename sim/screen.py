"""sim/host.py's window: the field from every team's operator area at once, 2 x 2, with each team's text in its corner."""
import math

import glfw
import mujoco
import numpy as np

import config as C
import world
from window import add_field_labels

FONT, GRID = mujoco.mjtFont, mujoco.mjtGridPos


class Screen:
    def __init__(self, m, teams, title):
        if not glfw.init():
            raise SystemExit("can't open a window (glfw)")
        glfw.window_hint(glfw.SAMPLES, 4)
        self.window = glfw.create_window(1600, 900, title, None, None)
        if not self.window:
            raise SystemExit("can't open a window (glfw)")
        glfw.make_context_current(self.window)
        glfw.swap_interval(0)                     # the host's loop sets the pace, not the screen
        self.m, self.teams = m, teams
        m.vis.global_.fovy = C.OPERATOR_FOVY      # the views are free cameras: they use the model's fovy
        self.d = mujoco.MjData(m)                 # its own copy of the field: the physics runs on another thread
        self.scn = mujoco.MjvScene(m, maxgeom=10000)
        self.con = mujoco.MjrContext(m, mujoco.mjtFontScale.mjFONTSCALE_100)
        self.opt, self.pert = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.cams = {}
        self.aim = {}
        for team in teams:
            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            self.cams[team] = cam
            self.aim[team] = np.zeros(3)
        self.eyes = {team: np.array(world.operator_camera(team)) for team in teams}
        self.bids = {team: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, world.robot_part(team, "robot")) for team in teams}
        self.keys = []
        glfw.set_key_callback(self.window, lambda w, key, sc, action, mods:
                              self.keys.append(key) if action == glfw.PRESS else None)

    @property
    def closed(self):
        return glfw.window_should_close(self.window)

    def pressed(self):
        glfw.poll_events()
        keys, self.keys = self.keys, []
        return keys

    def _look(self, d, team):
        """Like OperatorLook: from the operator area, turned towards the robot (a little towards the centre)."""
        r = d.xpos[self.bids[team]]
        goal = np.array([r[0] * (1 - C.OPERATOR_LEAD), r[1] * (1 - C.OPERATOR_LEAD), 0.1])
        if max(abs(r[0]), abs(r[1])) > C.FIELD:
            goal = np.array([0.0, 0.0, 0.1])
        self.aim[team] += (goal - self.aim[team]) * 0.15
        v = self.aim[team] - self.eyes[team]
        cam = self.cams[team]
        cam.lookat[:] = self.aim[team]
        cam.distance = float(np.linalg.norm(v))
        cam.azimuth = math.degrees(math.atan2(v[1], v[0]))
        cam.elevation = math.degrees(math.asin(v[2] / cam.distance))
        return cam

    def draw(self, qpos, views, top="", bottom="", labels=True):
        """qpos: the field. views: {team: (text_left, text_right, lines, middle)} in TEAMS
        order, 2 x 2. top: big text where the views meet (countdown), bottom: messages to everyone."""
        w, h = glfw.get_framebuffer_size(self.window)
        if w == 0 or h == 0:                      # minimised
            return
        d = self.d
        d.qpos[:] = qpos
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_camlight(self.m, d)
        hw, hh = w // 2, h // 2
        for i, team in enumerate(self.teams):
            rect = mujoco.MjrRect((i % 2) * hw, (1 - i // 2) * hh, hw - 2, hh - 2)
            mujoco.mjv_updateScene(self.m, d, self.opt, self.pert, self._look(d, team), mujoco.mjtCatBit.mjCAT_ALL, self.scn)
            if labels:
                add_field_labels(self.scn, team)
            mujoco.mjr_render(rect, self.scn, self.con)
            left, right, lines, middle = views[team]
            if left:
                mujoco.mjr_overlay(FONT.mjFONT_NORMAL, GRID.mjGRID_TOPLEFT, rect, left, right, self.con)
            if lines:
                mujoco.mjr_overlay(FONT.mjFONT_NORMAL, GRID.mjGRID_BOTTOMLEFT, rect, lines, "", self.con)
            if middle:
                mid = mujoco.MjrRect(rect.left, rect.bottom + rect.height // 2 - 60, rect.width, 120)
                mujoco.mjr_overlay(FONT.mjFONT_BIG, GRID.mjGRID_TOP, mid, middle, "", self.con)
        if top:
            mujoco.mjr_overlay(FONT.mjFONT_BIG, GRID.mjGRID_BOTTOM, mujoco.MjrRect(0, hh, w, hh), top, "", self.con)
        if bottom:
            mujoco.mjr_overlay(FONT.mjFONT_NORMAL, GRID.mjGRID_TOP, mujoco.MjrRect(0, 0, w, hh), bottom, "", self.con)
        glfw.swap_buffers(self.window)

    def close(self):
        self.con.free()
        glfw.destroy_window(self.window)
        glfw.terminate()
