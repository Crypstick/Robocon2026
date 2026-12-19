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
    """For a side: (outward normal, the direction the drawing lists its bins in: left to right / top to bottom)."""
    return {"north": ((0, 1), (1, 0)), "south": ((0, -1), (1, 0)),
            "east": ((1, 0), (0, -1)), "west": ((-1, 0), (0, -1))}[side]


def bin_centres_along():
    """Bin centre offsets along a side: 4 bins with BIN_GAP between and beside them, centred (2600 in all)."""
    span = 4 * C.BIN_W + 5 * C.BIN_GAP
    first = -span / 2 + C.BIN_GAP + C.BIN_W / 2
    return [first + k * (C.BIN_W + C.BIN_GAP) for k in range(4)]


def bin_row_span():
    return 4 * C.BIN_W + 5 * C.BIN_GAP


def bins():
    out = []
    for cat in C.CATEGORIES:
        side = C.SIDE_OF_CATEGORY[cat]
        (nx, ny), (ax, ay) = _side_frame(side)
        d = HALF - C.BIN_D / 2
        for k, s in enumerate(bin_centres_along()):
            cx, cy = nx * d + ax * s, ny * d + ay * s
            hx = C.BIN_D / 2 if nx else C.BIN_W / 2
            hy = C.BIN_W / 2 if nx else C.BIN_D / 2
            out.append(Bin(C.BIN_ORDER[side][k], cat, side, cx, cy, hx, hy))
    return out


def _corner_signs(team=None):
    c = C.TEAM_CORNER[team or C.MY_TEAM]
    return (1 if "east" in c else -1), (1 if "north" in c else -1)


def _operator_edge(team=None):
    """The edge the operator stands at: OPERATOR_EDGE if it is one of the team corner's two edges."""
    corner = C.TEAM_CORNER[team or C.MY_TEAM]
    if C.OPERATOR_EDGE in corner:
        return C.OPERATOR_EDGE
    return "north" if "north" in corner else "south"


def start_pose(team=None):
    """(x, y, yaw) of the robot in its team's start area, facing away from the operator."""
    sx, sy = _corner_signs(team)
    c = HALF - C.EDGE - C.START_AREA / 2
    yaw = {"north": -math.pi / 2, "south": math.pi / 2, "east": math.pi, "west": 0.0}[_operator_edge(team)]
    return sx * c, sy * c, yaw


def operator_camera(team=None):
    """Operator's eye: in the team's operator area just outside the start corner, ~1.6 m above the venue floor."""
    sx, sy = _corner_signs(team)
    c = HALF - C.EDGE - C.START_AREA / 2
    out = HALF + 0.5
    z = C.EYE_HEIGHT - C.FIELD_RAISE
    if _operator_edge(team) in ("north", "south"):
        return sx * c, sy * out, z
    return sx * out, sy * c, z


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


def _xy(side, d, a):
    """World (x, y) of a point `d` out from the centre towards `side` and `a` along it (drawing order)."""
    (nx, ny), (ax, ay) = _side_frame(side)
    return nx * d + ax * a, ny * d + ay * a


def _hxy(side, hd, ha):
    """World half extents of a box `hd` deep (towards the edge) and `ha` long (along it)."""
    return (hd, ha) if side in ("east", "west") else (ha, hd)


def _bin_body(b, i):
    """Open-top container: white walls, team-coloured floor and rim, and the team number as dots on the field side."""
    t = 0.006
    white = "0.95 0.95 0.95 1"
    team = _rgba(C.TEAM_RGBA[b.team])
    g = [f'<geom type="box" size="{b.hx:.4f} {b.hy:.4f} {t/2}" pos="0 0 {t/2}" rgba="{team}"/>']
    for sx in (-1, 1):
        g.append(f'<geom type="box" size="{t/2} {b.hy:.4f} {C.BIN_H/2}" pos="{sx*(b.hx-t/2):.4f} 0 {C.BIN_H/2}" '
                 f'rgba="{white}"/>')
        g.append(f'<geom type="box" size="{t/2+0.001} {b.hy:.4f} 0.01" pos="{sx*(b.hx-t/2):.4f} 0 {C.BIN_H-0.01}" '
                 f'rgba="{team}" contype="0" conaffinity="0"/>')
    for sy in (-1, 1):
        g.append(f'<geom type="box" size="{b.hx:.4f} {t/2} {C.BIN_H/2}" pos="0 {sy*(b.hy-t/2):.4f} {C.BIN_H/2}" '
                 f'rgba="{white}"/>')
        g.append(f'<geom type="box" size="{b.hx:.4f} {t/2+0.001} 0.01" pos="0 {sy*(b.hy-t/2):.4f} {C.BIN_H-0.01}" '
                 f'rgba="{team}" contype="0" conaffinity="0"/>')
    # team number (1-4, as on the drawing) as dots on the wall facing the field
    (nx, ny), (ax, ay) = _side_frame(b.side)
    n = C.TEAMS.index(b.team) + 1
    for k in range(n):
        o = (k - (n - 1) / 2) * 0.04
        fx, fy = -nx * (b.hx + 0.001) + ax * o, -ny * (b.hy + 0.001) + ay * o
        g.append(f'<geom type="sphere" size="0.012" pos="{fx:.4f} {fy:.4f} {C.BIN_H*0.6:.4f}" rgba="0.1 0.1 0.1 1" '
                 f'contype="0" conaffinity="0"/>')
    return f'<body name="bin_{i}" pos="{b.cx:.4f} {b.cy:.4f} 0">{"".join(g)}</body>'


def _slope_meshes():
    """Hatched slopes: on each side, from the corner to the bin row, rising from the floor 400 in to SLOPE_H at the
    outer edge; neighbouring sides meet on the corner diagonal. (mesh assets, absolute coordinates)"""
    assets, geoms = [], []
    o, i = HALF, HALF - C.EDGE
    end = bin_row_span() / 2
    for side in ("north", "south", "east", "west"):
        for sgn in (-1, 1):
            a0, a1 = sgn * HALF, sgn * end
            pts = [(*_xy(side, o, a0), 0), (*_xy(side, o, a1), 0), (*_xy(side, o, a0), C.SLOPE_H),
                   (*_xy(side, o, a1), C.SLOPE_H), (*_xy(side, i, sgn * i), 0), (*_xy(side, i, a1), 0)]
            name = f"slope_{side}_{'a' if sgn < 0 else 'b'}"
            assets.append(f'<mesh name="{name}" vertex="{" ".join(_f(p) for p in pts)}"/>')
            geoms.append(f'<geom type="mesh" mesh="{name}" material="slope"/>')
    return "".join(assets), "".join(geoms)


def _field_layout():
    """Bin rows (closed-off category-coloured gaps between the bins), sorting area plates, start areas, the
    waste scattering area and the operator areas outside, as in the drawing."""
    out = []
    span = bin_row_span()
    vis = 'contype="0" conaffinity="0"'
    for cat in C.CATEGORIES:
        side = C.SIDE_OF_CATEGORY[cat]
        col = _rgba(C.CATEGORY_RGBA[cat])
        # the 320 gaps either side of each bin: closed blocks, black edge on the field side
        for k in range(5):
            a = -span / 2 + C.BIN_GAP / 2 + k * (C.BIN_GAP + C.BIN_W)
            x, y = _xy(side, HALF - C.BIN_D / 2, a)
            hx, hy = _hxy(side, C.BIN_D / 2, C.BIN_GAP / 2)
            out.append(f'<geom type="box" size="{hx:.4f} {hy:.4f} {C.BIN_H/2}" pos="{x:.4f} {y:.4f} {C.BIN_H/2}" '
                       f'rgba="{col}"/>')
            x, y = _xy(side, HALF - C.BIN_D - 0.004, a)
            hx, hy = _hxy(side, 0.004, C.BIN_GAP / 2)
            out.append(f'<geom type="box" size="{hx:.4f} {hy:.4f} {C.BIN_H/2 + 0.003}" '
                       f'pos="{x:.4f} {y:.4f} {C.BIN_H/2 + 0.003}" rgba="0.05 0.05 0.05 1" {vis}/>')
        # sorting area plate (12 mm step) in front of the bins
        x, y = _xy(side, HALF - C.EDGE - C.AREA_DEPTH / 2, 0)
        hx, hy = _hxy(side, C.AREA_DEPTH / 2, C.AREA_LEN[side] / 2)
        out.append(f'<geom name="area_{cat}" type="box" size="{hx:.4f} {hy:.4f} {C.STEP_H/2}" '
                   f'pos="{x:.4f} {y:.4f} {C.STEP_H/2}" rgba="{col}" friction="1 0.01 0.001"/>')
    c = HALF - C.EDGE - C.START_AREA / 2
    band = C.OPERATOR_BAND
    zv = -C.FIELD_RAISE + 0.001
    for team in C.TEAMS:
        sx, sy = _corner_signs(team)
        col = _rgba(C.TEAM_AREA_RGBA[team])
        out.append(f'<geom type="box" size="{C.START_AREA/2} {C.START_AREA/2} 0.0006" pos="{sx*c} {sy*c} 0.0006" '
                   f'rgba="{col}" {vis}/>')
        # operator area: an L outside the team's corner, half of each of the two sides
        out.append(f'<geom type="box" size="{(HALF + band)/2:.4f} {band/2} 0.001" '
                   f'pos="{sx*(HALF + band)/2:.4f} {sy*(HALF + band/2):.4f} {zv}" rgba="{col}" {vis}/>')
        out.append(f'<geom type="box" size="{band/2} {HALF/2:.4f} 0.001" '
                   f'pos="{sx*(HALF + band/2):.4f} {sy*HALF/2:.4f} {zv}" rgba="{col}" {vis}/>')
    out.append(f'<geom type="box" size="{C.SCATTER/2} {C.SCATTER/2} 0.0006" pos="0 0 0.0006" '
               f'rgba="{_rgba(C.SCATTER_RGBA)}" {vis}/>')
    return "".join(out)


CATEGORY_LABEL = {"combustible": "COMBUSTIBLE", "plastic": "PLASTIC", "battery": "LI-ION BATTERY",
                  "recyclable": "RECYCLABLE"}


def field_labels(my_team=None):
    """(x, y, z, text) for the text the viewer draws on the field: each sorting area's category, the start areas
    and the scatter area."""
    out = []
    for cat in C.CATEGORIES:
        x, y = _xy(C.SIDE_OF_CATEGORY[cat], HALF - C.EDGE - C.AREA_DEPTH / 2, 0)
        out.append((x, y, 0.05, CATEGORY_LABEL[cat]))
    c = HALF - C.EDGE - C.START_AREA / 2
    for n, team in enumerate(C.TEAMS, 1):
        sx, sy = _corner_signs(team)
        out.append((sx * c, sy * c, 0.05, f"start {n} {team}" + (" (you)" if team == (my_team or C.MY_TEAM) else "")))
    out.append((0.0, 0.0, 0.05, "scatter area"))
    return out


def robot_part(team, part):
    """Name of a robot's body / joint / site / geom in the model: every robot has the same parts."""
    return f"{team}_{part}"


def _robot(team, cameras):
    """One robot standing in its team's start area; `cameras` adds its chase and arm close-up views."""
    x, y, _ = start_pose(team)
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
    basket = (f'<body name="{team}_basket" pos="{b[0]:.4f} {b[1]:.4f} {bz:.4f}">'
              f'<geom type="box" size="{bw/2} {bd/2} 0.003" pos="0 0 0.003" rgba="0.9 0.9 0.9 0.6" {vis}/>'
              f'<geom type="box" size="0.003 {bd/2} {bh/2}" pos="{bw/2} 0 {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<geom type="box" size="0.003 {bd/2} {bh/2}" pos="{-bw/2} 0 {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<geom type="box" size="{bw/2} 0.003 {bh/2}" pos="0 {bd/2} {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<geom type="box" size="{bw/2} 0.003 {bh/2}" pos="0 {-bd/2} {bh/2}" rgba="0.9 0.9 0.9 0.4" {vis}/>'
              f'<site name="{team}_basket_site" pos="0 0 {bh}" size="0.01"/></body>')
    ftop = max(z1 + 0.06, u[2] - 0.12)
    uncapper = (f'<body name="{team}_uncapper" pos="{u[0]:.4f} {u[1]:.4f} 0">'
                f'<geom type="cylinder" size="0.012 {(ftop - 0.05 - z1)/2:.4f}" pos="0 0 {(ftop - 0.05 + z1)/2:.4f}" '
                f'rgba="0.3 0.3 0.3 1" {vis}/>'
                f'<body name="{team}_funnel" pos="0 0 {ftop - 0.025:.4f}"><joint name="{team}_j_uncapper" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
                f'<geom type="cylinder" size="0.0435 0.025" rgba="0.12 0.12 0.12 0.85" {vis}/>'
                f'<geom type="box" size="0.044 0.004 0.026" rgba="0.9 0.4 0.1 1" {vis}/></body>'
                f'<site name="{team}_funnel_site" pos="0 0 {ftop:.4f}" size="0.01"/></body>')
    L1, L2, H = C.BOOM_LEN, C.WRIST_LEN, C.HAND_LEN
    ab = C.ARM_BASE
    pedestal = (f'<geom type="cylinder" size="0.085 {(ab[2] - z1) / 2:.4f}" pos="{ab[0]} {ab[1]} {(ab[2] + z1) / 2:.4f}" '
                f'rgba="0.35 0.35 0.38 1" {vis}/>') if ab[2] > z1 + 0.005 else ""   # turntable bearing / mount
    fh = (H + 0.015 - 0.03) / 2      # half length of a finger: from the palm to just past the grip centre
    arm = (f'<body name="{team}_turntable" pos="{_f(C.ARM_BASE)}" gravcomp="1">'
           f'<joint name="{team}_j_shoulder" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="cylinder" size="0.07 0.015" pos="0 0 0.015" rgba="0.25 0.25 0.28 1" {vis}/>'
           f'<body name="{team}_boom" pos="{C.PIVOT_FORWARD} 0 {C.PIVOT_UP}" gravcomp="1"><joint name="{team}_j_elbow" type="hinge" axis="0 -1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="capsule" size="0.018" fromto="0 0 0 {L1} 0 0" rgba="0.85 0.85 0.88 1" {vis}/>'
           f'<body name="{team}_wrist" pos="{L1} 0 0" gravcomp="1"><joint name="{team}_j_wrist" type="hinge" axis="0 -1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="cylinder" size="0.03 0.03" euler="90 0 0" rgba="0.3 0.3 0.32 1" {vis}/>'
           f'<geom type="capsule" size="0.014" fromto="0 0 0 {L2:.4f} 0 0" rgba="0.85 0.85 0.88 1" {vis}/>'
           # the hand: its x axis is the jaws' direction (down at HOME); wrist_rotate turns it about that axis
           f'<body name="{team}_hand" pos="{L2:.4f} 0 0" axisangle="0 -1 0 {math.degrees(C.HAND_PITCH):.2f}" gravcomp="1">'
           f'<body name="{team}_roll" gravcomp="1"><joint name="{team}_j_roll" type="hinge" axis="1 0 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="cylinder" size="0.018 0.02" euler="0 90 0" rgba="0.3 0.3 0.32 1" {vis}/>'
           f'<geom type="box" size="0.01 0.07 0.014" pos="0.02 0 0" rgba="0.25 0.25 0.28 1" {vis}/>'
           f'<site name="{team}_grip" pos="{H:.4f} 0 0" size="0.008" rgba="1 0 0 0.5"/>'
           f'<body name="{team}_jaw_l" pos="0.03 0 0" gravcomp="1"><joint name="{team}_j_jaw_l" type="slide" axis="0 1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="box" size="{fh:.4f} 0.004 0.014" pos="{fh:.4f} 0 0" rgba="0.95 0.5 0.1 1" {vis}/></body>'
           f'<body name="{team}_jaw_r" pos="0.03 0 0" gravcomp="1"><joint name="{team}_j_jaw_r" type="slide" axis="0 -1 0"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'
           f'<geom type="box" size="{fh:.4f} 0.004 0.014" pos="{fh:.4f} 0 0" rgba="0.95 0.5 0.1 1" {vis}/></body>'
           f'</body></body></body></body></body>')
    cone = (f'<geom type="cylinder" size="0.016 0.028" pos="{-L/2 + 0.05:.3f} 0 {z1 + 0.028:.3f}" '
            f'rgba="{_rgba(C.TEAM_RGBA[team])}" {vis}/>')
    arrow = (f'<geom type="box" size="0.06 0.012 0.002" pos="{L/2 - 0.08:.3f} 0 {z1 + 0.002:.3f}" '
             f'rgba="1 1 1 1" {vis}/>')
    views = (f'<camera name="chase" pos="-1.1 0 0.85" xyaxes="0 -1 0 0.6 0 0.8"/>'
             f'<camera name="arm_closeup" pos="0.05 -0.55 0.55" mode="targetbody" target="{team}_wrist"/>') if cameras else ""
    # not rotated here: the slide joints must stay along world x / y. The start heading is set on the yaw hinge.
    return (f'<body name="{team}_robot" pos="{x:.4f} {y:.4f} 0">'
            f'<joint name="{team}_rx" type="slide" axis="1 0 0" damping="0"/>'
            f'<joint name="{team}_ry" type="slide" axis="0 1 0" damping="0"/>'
            f'<joint name="{team}_ryaw" type="hinge" axis="0 0 1" damping="0"/>'
            f'<inertial pos="0 0 0.07" mass="{C.ROBOT_MASS}" diaginertia="0.3 0.3 0.5"/>'
            f'<geom name="{team}_chassis" type="box" size="{L/2} {W/2} {(z1-z0)/2:.4f}" pos="0 0 {(z0+z1)/2:.4f}" '
            f'rgba="{_rgba(C.TEAM_RGBA[team])}" mass="0" friction="0.3 0.005 0.0001"/>'
            f'<geom type="box" size="{L/2 - 0.02} {W/2 - 0.02} 0.004" pos="0 0 {z1 + 0.004:.4f}" '
            f'rgba="0.85 0.85 0.85 0.9" {vis}/>'
            f'{"".join(wheels)}{cone}{arrow}{basket}{uncapper}{pedestal}{arm}'
            f'{views}</body>')


def build_xml(teams=None, view_team=None):
    """The field with a robot for each of `teams`. The cameras are `view_team`'s (default: MY_TEAM for both); they don't
    change the state, so every LAN player can build their own view of the same match."""
    view_team = view_team or C.MY_TEAM
    bl = bins()
    ox, oy, oz = operator_camera(view_team)
    robots = "".join(_robot(team, team == view_team) for team in teams or [C.MY_TEAM])
    items = []
    for n, (name, kind) in enumerate(item_specs()):
        items.append(_item_body(name, kind, (20 + (n % 10) * 0.2, 20 + (n // 10) * 0.2, -C.FIELD_RAISE + 0.05)))
    slope_assets, slopes = _slope_meshes()
    return f"""<mujoco model="tsuyama_robocon_2026">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="{C.PHYSICS_DT}" integrator="implicitfast" cone="elliptic"/>
  <visual><global offwidth="1600" offheight="900"/><quality shadowsize="4096"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.3 0.3 0.3" specular="0 0 0"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.35 0.4 0.5" rgb2="0.1 0.1 0.12" width="256" height="256"/>
    <texture name="floor" type="2d" builtin="checker" rgb1="0.86 0.86 0.86" rgb2="0.83 0.83 0.83" width="512" height="512"/>
    <material name="floor" texture="floor" texrepeat="9 9"/>
    <material name="slope" rgba="0.62 0.62 0.64 1"/>
    {slope_assets}
    <texture name="hall" type="2d" builtin="checker" rgb1="0.35 0.35 0.37" rgb2="0.3 0.3 0.32" width="512" height="512"/>
    <material name="hall" texture="hall" texrepeat="40 40"/>
    <material name="wood" rgba="0.72 0.55 0.35 1"/>
  </asset>
  <worldbody>
    <light pos="0 0 6" dir="0 0 -1" diffuse="0.45 0.45 0.45" specular="0.05 0.05 0.05" castshadow="true"/>
    <geom name="venue" type="plane" size="20 20 0.1" pos="0 0 {-C.FIELD_RAISE}" material="hall"/>
    <geom name="field" type="box" size="{HALF} {HALF} {C.FIELD_RAISE/2}" pos="0 0 {-C.FIELD_RAISE/2}" material="floor" friction="1 0.01 0.001"/>
    {_field_layout()}
    {slopes}
    {"".join(_bin_body(b, i) for i, b in enumerate(bl))}
    <body name="look" mocap="true" pos="{1.0 * (1 if ox > 0 else -1)} {1.0 * (1 if oy > 0 else -1)} 0"/>
    <camera name="operator" pos="{ox:.3f} {oy:.3f} {oz:.3f}" mode="targetbody" target="look" fovy="{C.OPERATOR_FOVY}"/>
    <camera name="top" pos="0 0 8.2" xyaxes="1 0 0 0 1 0" fovy="45"/>
    {robots}
    {"".join(items)}
  </worldbody>
</mujoco>"""
