"""Builds the MuJoCo world (field, bins, items, robot) as MJCF, plus the layout tables the game logic needs."""
import math
from dataclasses import dataclass

import config as C
import kin

HALF = C.FIELD / 2


@dataclass
class Bin:
    team: str
    category: str
    side: str
    cx: float
    cy: float
    hx: float     # half extents in world x / y
    hy: float

    def contains(self, x, y, margin=0.0):
        return abs(x - self.cx) <= self.hx + margin and abs(y - self.cy) <= self.hy + margin


def _side_frame(side):
    """For a side: (outward normal, along-the-edge unit vector pointing to the bins' 'left' seen from inside)."""
    return {"north": ((0, 1), (-1, 0)), "south": ((0, -1), (1, 0)),
            "east": ((1, 0), (0, 1)), "west": ((-1, 0), (0, -1))}[side]


def bin_centres_along():
    """Bin centre offsets along a side: 4 bins with BIN_GAP between and beside them, centred."""
    span = 4 * C.BIN_W + 5 * C.BIN_GAP
    first = -span / 2 + C.BIN_GAP + C.BIN_W / 2
    return [first + k * (C.BIN_W + C.BIN_GAP) for k in range(4)]


def bins():
    out = []
    for cat in C.CATEGORIES:
        side = C.SIDE_OF_CATEGORY[cat]
        (nx, ny), (ax, ay) = _side_frame(side)
        for k, s in enumerate(bin_centres_along()):
            # 'left to right seen from inside looking out' = from +along... order[0] is leftmost
            t = -s
            d = HALF + C.BIN_D / 2
            cx, cy = nx * d + ax * t, ny * d + ay * t
            hx = C.BIN_D / 2 if nx else C.BIN_W / 2
            hy = C.BIN_W / 2 if nx else C.BIN_D / 2
            out.append(Bin(C.BIN_ORDER[side][k], cat, side, cx, cy, hx, hy))
    return out


def start_pose():
    """(x, y, yaw) of the robot in its start area, facing north (away from the operator)."""
    sx = -1 if "west" in C.START_CORNER else 1
    sy = -1 if "south" in C.START_CORNER else 1
    c = HALF - C.START_AREA / 2
    return sx * c, sy * c, math.pi / 2


def operator_camera():
    """Operator's eye: in the operation area beside the start corner, ~1.6 m above the venue floor."""
    sx = -1 if "west" in C.START_CORNER else 1
    sy = -1 if "south" in C.START_CORNER else 1
    return sx * (HALF - 0.3), sy * (HALF + 0.7), C.EYE_HEIGHT - C.FIELD_RAISE   # just behind the start corner


def _f(v):
    return " ".join(f"{x:.4f}" for x in v)


def _rgba(c):
    return _f(c)


def item_specs():
    """[(body name, kind)] in a fixed order; pooled caps last."""
    out = []
    for kind, spec in C.ITEMS.items():
        for i in range(spec["count"]):
            out.append((f"{kind}_{i}", kind))
    return out


def _item_body(name, kind, pos):
    s = C.ITEMS[kind]
    geom = f'type="{s["shape"]}" size="{_f(s["size"])}" rgba="{_rgba(s["rgba"])}"'
    extra = ""
    top = s["size"][1] if s["shape"] == "cylinder" else s["size"][2]
    if s.get("capped"):
        extra += (f'<geom name="{name}_cap" type="cylinder" size="0.015 0.009" pos="0 0 {top + 0.009:.4f}" '
                  f'rgba="{_rgba(C.CAP_RGBA)}" mass="0.002"/>')
    if s.get("lidded"):
        extra += (f'<geom name="{name}_lid" type="cylinder" size="0.047 0.006" pos="0 0 {top + 0.006:.4f}" '
                  f'rgba="{_rgba(C.LID_RGBA)}" mass="0.003"/>')
    if s.get("sticker"):
        extra += (f'<geom type="box" size="0.008 0.008 0.0008" pos="0 0 {top + 0.0008:.4f}" contype="0" '
                  f'conaffinity="0" rgba="{_rgba(C.STICKER_RGBA)}" mass="0"/>')
    return (f'<body name="{name}" pos="{_f(pos)}"><freejoint name="{name}_j"/>'
            f'<geom name="{name}_g" {geom} mass="{s["mass"]}" friction="{C.ITEM_FRICTION} 0.01 0.001"/>{extra}</body>')


def _bin_body(b, i):
    t = 0.006
    rgba = list(C.TEAM_RGBA[b.team])
    rgba[3] = 0.85
    g = []
    g.append(f'<geom type="box" size="{b.hx:.4f} {b.hy:.4f} {t/2}" pos="0 0 {t/2}" rgba="{_rgba(rgba)}"/>')
    for sx in (-1, 1):
        g.append(f'<geom type="box" size="{t/2} {b.hy:.4f} {C.BIN_H/2}" pos="{sx*(b.hx-t/2):.4f} 0 {C.BIN_H/2}" '
                 f'rgba="{_rgba(rgba)}"/>')
    for sy in (-1, 1):
        g.append(f'<geom type="box" size="{b.hx:.4f} {t/2} {C.BIN_H/2}" pos="0 {sy*(b.hy-t/2):.4f} {C.BIN_H/2}" '
                 f'rgba="{_rgba(rgba)}"/>')
    # stand down to the venue floor, and a category label strip on the rim facing the field
    g.append(f'<geom type="box" size="{b.hx*0.8:.4f} {b.hy*0.8:.4f} {C.FIELD_RAISE/2}" pos="0 0 {-C.FIELD_RAISE/2}" '
             f'rgba="0.3 0.3 0.3 1"/>')
    return f'<body name="bin_{i}" pos="{b.cx:.4f} {b.cy:.4f} 0">{"".join(g)}</body>'


def _walls(bin_list):
    """Wall segments around the field with an opening in front of each bin."""
    out = []
    n = 0
    for side in ("north", "south", "east", "west"):
        (nx, ny), (ax, ay) = _side_frame(side)
        openings = sorted((-s - C.BIN_W / 2, -s + C.BIN_W / 2) for s in bin_centres_along())
        cuts = [-HALF - C.WALL_T]
        for a, b in openings:
            cuts += [a, b]
        cuts.append(HALF + C.WALL_T)
        for a, b in zip(cuts[0::2], cuts[1::2]):
            mid, half = (a + b) / 2, (b - a) / 2
            d = HALF + C.WALL_T / 2
            cx, cy = nx * d + ax * mid, ny * d + ay * mid
            hx = C.WALL_T / 2 if nx else half
            hy = half if nx else C.WALL_T / 2
            out.append(f'<geom name="wall_{n}" type="box" size="{hx:.4f} {hy:.4f} {C.WALL_H/2}" '
                       f'pos="{cx:.4f} {cy:.4f} {C.WALL_H/2}" material="wood"/>')
            n += 1
        # sorting area step in front of the bins (inside the field)
        span = 4 * C.BIN_W + 3 * C.BIN_GAP          # just the bins, clear of the corner start areas
        d = HALF - 0.125
        cx, cy = nx * d, ny * d
        hx = 0.125 if nx else span / 2
        hy = span / 2 if nx else 0.125
        out.append(f'<geom type="box" size="{hx:.4f} {hy:.4f} {C.STEP_H/2}" pos="{cx:.4f} {cy:.4f} {C.STEP_H/2}" '
                   f'rgba="0.45 0.45 0.5 1"/>')
    return "".join(out)


def _robot(x, y, yaw):
    L, W = C.CHASSIS
    z0, z1 = C.CHASSIS_Z
    wheels = []
    r = C.WHEEL_DIAMETER / 2
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        # X-drive: omni wheels in the corners at 45 deg, each axle pointing at the centre (fromto = the axle)
        cx, cy, h = sx * (L / 2 - 0.06), sy * (W / 2 - 0.06), 0.02 / math.sqrt(2)
        wheels.append(f'<geom type="cylinder" size="{r:.4f}" fromto="{cx - sx*h:.4f} {cy - sy*h:.4f} {r:.4f} '
                      f'{cx + sx*h:.4f} {cy + sy*h:.4f} {r:.4f}" contype="0" conaffinity="0" '
                      f'rgba="0.15 0.15 0.15 1" mass="0"/>')
    u = kin.uncapper_site()
    b = kin.basket_site()
    bw, bd, bh = C.BASKET_SIZE
    btop = min(b[2] - 0.05, z1 + bh)
    bz = btop - bh
    vis = 'contype="0" conaffinity="0" mass="0"'
    basket = (f'<body name="basket" pos="{b[0]:.4f} {b[1]:.4f} {bz:.4f}">'
              f'<geom type="box" size="{bw/2} {bd/2} 0.003" pos="0 0 0.003" rgba="0.9 0.9 0.9 0.6" {vis}/>'
              f'<geom type="box" size="0.003 {bd/2} {bh/2}" pos="{bw/2} 0 {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<geom type="box" size="0.003 {bd/2} {bh/2}" pos="{-bw/2} 0 {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<geom type="box" size="{bw/2} 0.003 {bh/2}" pos="0 {bd/2} {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<geom type="box" size="{bw/2} 0.003 {bh/2}" pos="0 {-bd/2} {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<site name="basket_site" pos="0 0 {bh}" size="0.01"/></body>')
    ftop = max(z1 + 0.06, u[2] - 0.12)
    uncapper = (f'<body name="uncapper" pos="{u[0]:.4f} {u[1]:.4f} 0">'
                f'<geom type="cylinder" size="0.012 {(ftop - 0.05 - z1)/2:.4f}" pos="0 0 {(ftop - 0.05 + z1)/2:.4f}" '
                f'rgba="0.3 0.3 0.3 1" {vis}/>'
                f'<body name="funnel" pos="0 0 {ftop - 0.025:.4f}"><joint name="j_uncapper" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
                f'<geom type="cylinder" size="0.0435 0.025" rgba="0.12 0.12 0.12 0.85" {vis}/>'
                f'<geom type="box" size="0.044 0.004 0.026" rgba="0.9 0.4 0.1 1" {vis}/></body>'
                f'<site name="funnel_site" pos="0 0 {ftop:.4f}" size="0.01"/></body>')
    L1, L2, H = C.BOOM_LEN, C.WRIST_LEN, C.HAND_LEN
    ab = C.ARM_BASE
    pedestal = (f'<geom type="cylinder" size="0.085 {(ab[2] - z1) / 2:.4f}" pos="{ab[0]} {ab[1]} {(ab[2] + z1) / 2:.4f}" '
                f'rgba="0.35 0.35 0.38 1" {vis}/>') if ab[2] > z1 + 0.005 else ""   # turntable bearing / mount
    fh = (H + 0.015 - 0.03) / 2      # half length of a finger: from the palm to just past the grip centre
    arm = (f'<body name="turntable" pos="{_f(C.ARM_BASE)}" gravcomp="1">'
           f'<joint name="j_shoulder" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="cylinder" size="0.07 0.015" pos="0 0 0.015" rgba="0.25 0.25 0.28 1" {vis}/>'
           f'<body name="boom" pos="0 0 {C.PIVOT_UP}" gravcomp="1"><joint name="j_elbow" type="hinge" axis="0 -1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="capsule" size="0.018" fromto="0 0 0 {L1} 0 0" rgba="0.85 0.85 0.88 1" {vis}/>'
           f'<body name="wrist" pos="{L1} 0 0" gravcomp="1"><joint name="j_wrist" type="hinge" axis="0 -1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="cylinder" size="0.03 0.03" euler="90 0 0" rgba="0.3 0.3 0.32 1" {vis}/>'
           f'<geom type="capsule" size="0.014" fromto="0 0 0 {L2:.4f} 0 0" rgba="0.85 0.85 0.88 1" {vis}/>'
           # the hand: its x axis is the jaws' direction (down at HOME); wrist_rotate turns it about that axis
           f'<body name="hand" pos="{L2:.4f} 0 0" axisangle="0 -1 0 {math.degrees(C.HAND_PITCH):.2f}" gravcomp="1">'
           f'<body name="roll" gravcomp="1"><joint name="j_roll" type="hinge" axis="1 0 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="cylinder" size="0.018 0.02" euler="0 90 0" rgba="0.3 0.3 0.32 1" {vis}/>'
           f'<geom type="box" size="0.01 0.07 0.014" pos="0.02 0 0" rgba="0.25 0.25 0.28 1" {vis}/>'
           f'<site name="grip" pos="{H:.4f} 0 0" size="0.008" rgba="1 0 0 0.5"/>'
           f'<body name="jaw_l" pos="0.03 0 0" gravcomp="1"><joint name="j_jaw_l" type="slide" axis="0 1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="box" size="{fh:.4f} 0.004 0.014" pos="{fh:.4f} 0 0" rgba="0.95 0.5 0.1 1" {vis}/></body>'
           f'<body name="jaw_r" pos="0.03 0 0" gravcomp="1"><joint name="j_jaw_r" type="slide" axis="0 -1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="box" size="{fh:.4f} 0.004 0.014" pos="{fh:.4f} 0 0" rgba="0.95 0.5 0.1 1" {vis}/></body>'
           f'</body></body></body></body></body>')
    cone = (f'<geom type="cylinder" size="0.016 0.028" pos="{-L/2 + 0.05:.3f} 0 {z1 + 0.028:.3f}" '
            f'rgba="{_rgba(C.TEAM_RGBA[C.MY_TEAM])}" {vis}/>')
    arrow = (f'<geom type="box" size="0.06 0.012 0.002" pos="{L/2 - 0.08:.3f} 0 {z1 + 0.002:.3f}" '
             f'rgba="1 1 1 1" {vis}/>')
    # not rotated here: the slide joints must stay along world x / y. The start heading is set on the yaw hinge.
    return (f'<body name="robot" pos="{x:.4f} {y:.4f} 0">'
            f'<joint name="rx" type="slide" axis="1 0 0" damping="0"/>'
            f'<joint name="ry" type="slide" axis="0 1 0" damping="0"/>'
            f'<joint name="ryaw" type="hinge" axis="0 0 1" damping="0"/>'
            f'<inertial pos="0 0 0.07" mass="{C.ROBOT_MASS}" diaginertia="0.3 0.3 0.5"/>'
            f'<geom name="chassis" type="box" size="{L/2} {W/2} {(z1-z0)/2:.4f}" pos="0 0 {(z0+z1)/2:.4f}" '
            f'rgba="{_rgba(C.TEAM_RGBA[C.MY_TEAM])}" mass="0" friction="0.3 0.005 0.0001"/>'
            f'<geom type="box" size="{L/2 - 0.02} {W/2 - 0.02} 0.004" pos="0 0 {z1 + 0.004:.4f}" '
            f'rgba="0.85 0.85 0.85 0.9" {vis}/>'
            f'{"".join(wheels)}{cone}{arrow}{basket}{uncapper}{pedestal}{arm}'
            f'<camera name="chase" pos="-1.1 0 0.85" xyaxes="0 -1 0 0.6 0 0.8"/>'
            f'<camera name="arm_closeup" pos="0.05 -0.55 0.55" mode="targetbody" target="wrist"/>'
            f'</body>')


def build_xml():
    bl = bins()
    x, y, yaw = start_pose()
    ox, oy, oz = operator_camera()
    items = []
    for n, (name, kind) in enumerate(item_specs()):
        items.append(_item_body(name, kind, (20 + (n % 10) * 0.2, 20 + (n // 10) * 0.2, -C.FIELD_RAISE + 0.05)))
    marks = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            c = HALF - C.START_AREA / 2
            marks.append(f'<geom type="box" size="{C.START_AREA/2} {C.START_AREA/2} 0.0005" '
                         f'pos="{sx*c} {sy*c} 0.0005" rgba="1 1 1 0.15" contype="0" conaffinity="0"/>')
    marks.append(f'<geom type="box" size="{C.SCATTER/2} {C.SCATTER/2} 0.0005" pos="0 0 0.0005" '
                 f'rgba="1 1 1 0.08" contype="0" conaffinity="0"/>')
    return f"""<mujoco model="tsuyama_robocon_2026">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="{C.PHYSICS_DT}" integrator="implicitfast" cone="elliptic"/>
  <visual><global offwidth="1600" offheight="900"/><quality shadowsize="4096"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.35 0.4 0.5" rgb2="0.1 0.1 0.12" width="256" height="256"/>
    <texture name="carpet" type="2d" builtin="checker" rgb1="0.22 0.32 0.25" rgb2="0.2 0.3 0.23" width="512" height="512"/>
    <material name="carpet" texture="carpet" texrepeat="8 8"/>
    <texture name="hall" type="2d" builtin="checker" rgb1="0.35 0.35 0.37" rgb2="0.3 0.3 0.32" width="512" height="512"/>
    <material name="hall" texture="hall" texrepeat="40 40"/>
    <material name="wood" rgba="0.72 0.55 0.35 1"/>
  </asset>
  <worldbody>
    <light pos="0 0 6" dir="0 0 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>
    <geom name="venue" type="plane" size="20 20 0.1" pos="0 0 {-C.FIELD_RAISE}" material="hall"/>
    <geom name="field" type="box" size="{HALF} {HALF} {C.FIELD_RAISE/2}" pos="0 0 {-C.FIELD_RAISE/2}" material="carpet" friction="1 0.01 0.001"/>
    {"".join(marks)}
    {_walls(bl)}
    {"".join(_bin_body(b, i) for i, b in enumerate(bl))}
    <body name="look" mocap="true" pos="{1.0 * (1 if ox > 0 else -1)} {1.0 * (1 if oy > 0 else -1)} 0"/>
    <camera name="operator" pos="{ox:.3f} {oy:.3f} {oz:.3f}" mode="targetbody" target="look" fovy="{C.OPERATOR_FOVY}"/>
    <camera name="top" pos="0 0 6.8" xyaxes="1 0 0 0 1 0" fovy="45"/>
    {_robot(x, y, yaw)}
    {"".join(items)}
  </worldbody>
</mujoco>"""
