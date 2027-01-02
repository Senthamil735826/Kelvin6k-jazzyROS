"""The tracked base (version 12): a differential track drive.

Two rubber tracks, one each side, each driven by its own motor through a
sprocket at the back. The belt runs round the sprocket and an idler at the
front and is pressed onto the ground by two road wheels:

        idler (front)  road  road  sprocket (back, driven)
            ( )         o     o        (*)
         ==============================       <- belt on the ground

* both tracks at the same speed: the base drives straight (forwards or back);
* different speeds: it drives on a curve;
* opposite speeds: it turns on the spot.

    v = (v_left + v_right) / 2          w = (v_right - v_left) / GAUGE
    v_left = v - w * GAUGE / 2          v_right = v + w * GAUGE / 2

The state of the tracks is how far each belt has run (m, `travel`); every
wheel on that side turns by travel / its radius, so the sprockets, idlers
and road wheels in Gazebo turn exactly as far as the base moves.

Plain Python (no ROS), so it is tested on its own. urdf() writes the
tracks' part of urdf/brick_arm.urdf (a test checks the file matches it).
"""

import math
from dataclasses import dataclass

GAUGE = 0.40            # m between the two track centre lines
BELT_WIDTH = 0.09       # m
BELT = 0.015            # m: belt thickness (the cleats stand 0.012 m further out)
CLEAT = 0.012           # m
END_RADIUS = 0.08       # m: the belt runs round the sprocket and idler at this radius
ROAD_RADIUS = 0.045     # m
CENTRES = 0.44          # m from the sprocket centre to the idler centre
END_Z = BELT + END_RADIUS       # sprocket and idler axles, above the ground
ROAD_Z = BELT + ROAD_RADIUS     # road wheel axles
ROAD_X = 0.075                  # road wheels at +-this from the middle
LENGTH = CENTRES + 2 * (END_RADIUS + BELT)     # 0.63 m overall
WIDTH = GAUGE + BELT_WIDTH                     # 0.49 m overall
TOP = END_Z + END_RADIUS + BELT                # 0.19 m: top of the belt
SIDES = ('left', 'right')


@dataclass(frozen=True)
class Wheel:
    joint: str
    side: int           # 0 left, 1 right
    radius: float       # m: the belt (or the ground) runs on it at this radius
    x: float            # m along the chassis (+ = front)
    z: float            # m above the ground
    kind: str           # sprocket, road, idler


def _wheels():
    out = []
    for k, side in enumerate(SIDES):
        out += [Wheel(f'track_{side}_sprocket', k, END_RADIUS, -CENTRES / 2, END_Z, 'sprocket'),
                Wheel(f'track_{side}_road_back', k, ROAD_RADIUS, -ROAD_X, ROAD_Z, 'road'),
                Wheel(f'track_{side}_road_front', k, ROAD_RADIUS, ROAD_X, ROAD_Z, 'road'),
                Wheel(f'track_{side}_idler', k, END_RADIUS, CENTRES / 2, END_Z, 'idler')]
    return tuple(out)


WHEELS = _wheels()
JOINTS = tuple(w.joint for w in WHEELS)
SPROCKETS = (JOINTS[0], JOINTS[4])          # left, right: they tell the belt travel


def side_y(side):
    """y of a track's centre line in the chassis frame (left is +y)."""
    return GAUGE / 2 if side == 0 else -GAUGE / 2


def side_speeds(v, w):
    """(left, right) belt speeds (m/s) for the base driving at v m/s and
    turning at w rad/s."""
    return v - w * GAUGE / 2, v + w * GAUGE / 2


def body_motion(v_left, v_right):
    """(v m/s, w rad/s) of the base for these belt speeds."""
    return (v_left + v_right) / 2, (v_right - v_left) / GAUGE


def angles(travel):
    """Joint positions for JOINTS when the belts have run travel = (left, right) m."""
    return [travel[w.side] / w.radius for w in WHEELS]


def rates(belt_speeds):
    """Joint velocities for JOINTS at belt speeds (left, right) m/s."""
    return [belt_speeds[w.side] / w.radius for w in WHEELS]


def travel_from(joints):
    """(left, right) belt travel (m) from joint positions {name: angle}."""
    return tuple(joints.get(SPROCKETS[k], 0.0) * END_RADIUS for k in (0, 1))


def turn_rate(speed_m_s, top=0.9):
    """rad/s turning on the spot with the belts at speed_m_s (no more than top)."""
    return min(top, speed_m_s / (GAUGE / 2))


# ------------------------------------------------------------------- URDF

def _f(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def _box(name, xyz, size, material, pitch=0.0):
    return (f'    <visual name="{name}">\n'
            f'      <origin xyz="{" ".join(_f(v) for v in xyz)}" rpy="0 {_f(pitch)} 0"/>\n'
            f'      <geometry><box size="{" ".join(_f(v) for v in size)}"/></geometry>\n'
            f'      <material name="{material}"/>\n'
            f'    </visual>\n')


def _cyl(name, xyz, radius, length, material, rpy='1.5708 0 0'):
    return (f'    <visual name="{name}">\n'
            f'      <origin xyz="{" ".join(_f(v) for v in xyz)}" rpy="{rpy}"/>\n'
            f'      <geometry><cylinder radius="{_f(radius)}" length="{_f(length)}"/></geometry>\n'
            f'      <material name="{material}"/>\n'
            f'    </visual>\n')


def _inertial(mass, r, length):
    ixx = mass * (3 * r * r + length * length) / 12
    iyy = mass * r * r / 2
    return (f'    <inertial>\n      <mass value="{_f(mass)}"/>\n'
            f'      <inertia ixx="{ixx:.5f}" ixy="0" ixz="0" iyy="{iyy:.5f}" iyz="0" '
            f'izz="{ixx:.5f}"/>\n    </inertial>\n')


def _belt(side):
    """Visuals of one belt (in the chassis frame): two straight runs, the
    ends round the sprocket and the idler in short pieces, and cleats."""
    y = side_y(side)
    rm = END_RADIUS + BELT / 2
    out = []
    out.append(_box('belt_top', (0, y, END_Z + rm), (CENTRES, BELT_WIDTH, BELT), 'rubber'))
    out.append(_box('belt_bottom', (0, y, END_Z - rm), (CENTRES, BELT_WIDTH, BELT), 'rubber'))
    n = 8
    piece = 2 * rm * math.tan(math.pi / (2 * n)) * 1.08
    for end, cx in (('front', CENTRES / 2), ('back', -CENTRES / 2)):
        for i in range(n):
            # angle round the axle in the x-z plane (0 = straight ahead)
            if end == 'front':
                phi = -math.pi / 2 + (i + 0.5) * math.pi / n
            else:
                phi = math.pi / 2 + (i + 0.5) * math.pi / n
            px, pz = cx + rm * math.cos(phi), END_Z + rm * math.sin(phi)
            out.append(_box(f'belt_{end}_{i}', (px, y, pz), (piece, BELT_WIDTH, BELT), 'rubber',
                            -(phi + math.pi / 2)))
            ro = END_RADIUS + BELT + CLEAT / 2
            out.append(_box(f'cleat_{end}_{i}', (cx + ro * math.cos(phi), y,
                                                 END_Z + ro * math.sin(phi)),
                            (0.016, BELT_WIDTH, CLEAT), 'rubber', -(phi + math.pi / 2)))
    k = 8
    for run, z in (('top', END_Z + END_RADIUS + BELT + CLEAT / 2),
                   ('bottom', END_Z - END_RADIUS - BELT - CLEAT / 2)):
        for i in range(k):
            x = -CENTRES / 2 + (i + 0.5) * CENTRES / k
            out.append(_box(f'cleat_{run}_{i}', (x, y, z), (0.016, BELT_WIDTH, CLEAT), 'rubber'))
    # the track frame the wheels hang on (inside the belt, inner side)
    inner = y - math.copysign(BELT_WIDTH / 2 - 0.006, y)
    out.append(_box('track_frame', (0, inner, END_Z), (CENTRES, 0.012, 0.05), 'dark'))
    return ''.join(out)


def _wheel_link(w):
    side = 1 if w.side == 0 else -1                # outer face is +y on the left
    face = side * (BELT_WIDTH / 2 - 0.006)
    r = w.radius - 0.004
    width = BELT_WIDTH - 0.016
    out = f'  <link name="{w.joint}_link">\n'
    out += _inertial(2.0 if w.kind != 'road' else 0.8, r, width)
    out += _cyl('rim', (0, 0, 0), r, width, 'motor' if w.kind == 'sprocket' else 'steel')
    if w.kind == 'sprocket':
        teeth = 12
        for i in range(teeth):
            a = 2 * math.pi * i / teeth
            rr = w.radius - 0.002
            out += _box(f'tooth_{i}', (rr * math.cos(a), 0, rr * math.sin(a)),
                        (0.018, width - 0.01, 0.018), 'motor', -a)
    out += _cyl('hub', (0, face, 0), r * 0.55, 0.008, 'steel' if w.kind == 'sprocket' else 'dark')
    out += _box('spoke', (0, face + side * 0.005, 0), (r * 1.5, 0.004, 0.014), 'dark')
    out += '  </link>\n'
    return out


def urdf():
    """The tracks' links and joints for urdf/brick_arm.urdf (between the
    BEGIN/END TRACKS markers): one fixed belt link per side, and a
    continuous joint for every sprocket, road wheel and idler."""
    out = ['  <!-- BEGIN TRACKS: written by brick_arm/tracks.py urdf(); edit there -->\n']
    for k, side in enumerate(SIDES):
        out.append(f'  <joint name="track_{side}_belt_fixed" type="fixed">\n'
                   f'    <parent link="chassis"/>\n    <child link="track_{side}_belt"/>\n'
                   f'    <origin xyz="0 0 0" rpy="0 0 0"/>\n  </joint>\n\n')
        out.append(f'  <link name="track_{side}_belt">\n'
                   + _inertial(4.0, 0.1, CENTRES) + _belt(k) + '  </link>\n\n')
    for w in WHEELS:
        out.append(f'  <joint name="{w.joint}" type="continuous">\n'
                   f'    <parent link="chassis"/>\n    <child link="{w.joint}_link"/>\n'
                   f'    <origin xyz="{_f(w.x)} {_f(side_y(w.side))} {_f(w.z)}" rpy="0 0 0"/>\n'
                   f'    <axis xyz="0 1 0"/>\n'
                   f'    <limit effort="300" velocity="{_f(30.0)}"/>\n  </joint>\n\n')
        out.append(_wheel_link(w) + '\n')
    out.append('  <!-- END TRACKS -->\n')
    return ''.join(out)


def control_joints():
    """The tracks' joints for the <ros2_control> block."""
    return ''.join(f'    <joint name="{j}">\n      <command_interface name="position"/>\n'
                   f'      <state_interface name="position"/>\n'
                   f'      <state_interface name="velocity"/>\n    </joint>\n' for j in JOINTS)


def describe():
    return (f'two rubber tracks {LENGTH * 1000:.0f} mm long, {BELT_WIDTH * 1000:.0f} mm wide, '
            f'{GAUGE * 1000:.0f} mm apart (base {LENGTH * 1000:.0f} x {WIDTH * 1000:.0f} mm)')
