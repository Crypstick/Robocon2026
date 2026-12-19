"""Arm angles from servo steps, and where the gripper ends up (robot frame). Shared by the world builder (to place the
basket and uncapper) and the simulator (to drive the arm joints)."""
import math

import numpy as np

import config as C


def joint_angles(steps):
    """servo steps by role -> joint angles (rad): shoulder yaw, elbow pitch, wrist pitch (relative), wrist roll."""
    h = C.HOME_STEPS
    return {
        "shoulder": C.SHOULDER_HOME_ANGLE + (steps["shoulder"] - h["shoulder"]) * C.STEP * C.SHOULDER_RATIO,
        "elbow": C.ELBOW_HOME_ANGLE + (steps["elbow"] - h["elbow"]) * C.STEP * C.ELBOW_RATIO,
        "wrist": C.WRIST_HOME_ANGLE + (steps["wrist_down"] - h["wrist_down"]) * C.STEP * C.WRIST_RATIO,
        "roll": (steps["wrist_rotate"] - h["wrist_rotate"]) * C.STEP,
    }


def grip_point(steps):
    """Centre between the jaws in the robot frame, and the direction the jaws point (unit vector)."""
    a = joint_angles({**C.HOME_STEPS, **steps})
    yaw, phi = a["shoulder"], a["elbow"]
    b = phi + a["wrist"]
    j = b + C.HAND_PITCH          # the jaws' direction (pitch from horizontal)
    reach = C.PIVOT_FORWARD + C.BOOM_LEN * math.cos(phi) + C.WRIST_LEN * math.cos(b) + C.HAND_LEN * math.cos(j)
    up = C.BOOM_LEN * math.sin(phi) + C.WRIST_LEN * math.sin(b) + C.HAND_LEN * math.sin(j)
    base = np.array(C.ARM_BASE) + [0, 0, C.PIVOT_UP]
    p = base + [reach * math.cos(yaw), reach * math.sin(yaw), up]
    d = np.array([math.cos(j) * math.cos(yaw), math.cos(j) * math.sin(yaw), math.sin(j)])
    return p, d


def jaw_gap(gripper_steps):
    """Jaw gap (m) for a gripper servo position (GRIP_GAP_TABLE)."""
    t = C.GRIP_GAP_TABLE
    if gripper_steps <= t[0][0]:
        return t[0][1]
    for (s0, g0), (s1, g1) in zip(t, t[1:]):
        if gripper_steps <= s1:
            return g0 + (g1 - g0) * (gripper_steps - s0) / (s1 - s0)
    return 0.0


def steps_for_gap(gap):
    """Gripper servo position where the jaws touch something `gap` wide."""
    t = C.GRIP_GAP_TABLE
    if gap >= t[0][1]:
        return t[0][0]
    for (s0, g0), (s1, g1) in zip(t, t[1:]):
        if gap >= g1:
            return round(s0 + (s1 - s0) * (g0 - gap) / (g0 - g1))
    return t[-1][0]


def uncapper_site():
    """Funnel axis position (robot frame): under where TO_UNCAPPER puts the gripper."""
    p, _ = grip_point(C.UNCAP_POSE)
    return p


def basket_site():
    p, _ = grip_point(C.BASKET_POSE)
    return p
