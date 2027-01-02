"""Version 10.2 (upload removed in 10.3): one standard brick, a wheeled base that
turns on the spot and drives along its heading with rolling wheels."""

import math
import os
import xml.etree.ElementTree as ET

import pytest

from brick_arm import layout as L
from brick_arm import tracks
from brick_arm import route
from brick_arm import wall_gui as G
from brick_arm import wall_input
from brick_arm.wall_input import Ask

HERE = os.path.dirname(__file__)


def _rows(text):
    return [r.rstrip() for r in text.split('\n')]


# ------------------------------------------------------- one brick only

def test_the_window_and_terminal_offer_no_brick_choice():
    assert 'brick' not in [f[0] for f in G.FIELDS]
    assert 'brick_size' not in [f[0] for f in G.FIELDS]
    assert G.convert({k: str(v) for k, v in G.defaults().items()})['brick'] == L.DEFAULT_BRICK
    lay = L.plan(shape='straight')
    assert not any(a.startswith('wall_brick') for a in wall_input.launch_arguments(lay, {}))
    assert not hasattr(Ask, 'brick')


# ------------------------------------------------- the tracked base (v12)

def test_the_chassis_has_a_heading_and_two_tracks_of_turning_wheels():
    robot = ET.parse(os.path.join(HERE, '..', 'urdf', 'brick_arm.urdf')).getroot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    assert joints['chassis_yaw'].get('type') == 'continuous'
    assert joints['chassis_yaw'].find('parent').get('link') == 'base_link'
    assert route.BASE_JOINTS[3:] == tracks.JOINTS and len(tracks.JOINTS) == 8
    for w in tracks.WHEELS:
        j = joints[w.joint]
        assert j.get('type') == 'continuous' and j.find('parent').get('link') == 'chassis'
        assert j.find('axis').get('xyz') == '0 1 0'
        x, y, z = (float(v) for v in j.find('origin').get('xyz').split())
        assert abs(abs(y) - tracks.GAUGE / 2) < 1e-9 and (y > 0) == (w.side == 0)
        assert z == pytest.approx(w.radius + tracks.BELT)       # the belt runs under it
    control = robot.find('ros2_control')
    controlled = {j.get('name') for j in control.findall('joint')}
    assert set(route.BASE_JOINTS) <= controlled
    with open(os.path.join(HERE, '..', 'config', 'controllers.yaml')) as f:
        text = f.read()
    for name in route.BASE_JOINTS:
        assert f'- {name}' in text


def test_the_base_turns_on_the_spot_then_drives_along_its_heading():
    phases, heading = route.drive_plan([(1.0, 0.0), (1.0, 1.0)], (0.0, 0.0))
    assert [p[0] for p in phases] == ['drive', 'turn', 'drive']
    assert heading == pytest.approx(math.pi / 2)
    # Straight back along its heading: reverses, no turn.
    phases, heading = route.drive_plan([(-1.0, 0.0)], (0.0, 0.0))
    assert [p[0] for p in phases] == ['drive'] and phases[0][4] == -1 and heading == 0.0
    # Never turns more than 90 degrees: drives backwards instead.
    phases, _ = route.drive_plan([(0.3, -1.0)], (0.0, 0.0), math.radians(100))
    assert abs(phases[0][3] - phases[0][2]) <= math.pi / 2 + 1e-9


def test_while_driving_the_base_moves_only_along_its_heading():
    samples, _ = route.drive_samples([(1.0, 0.0), (1.0, 0.8), (-0.4, 0.8)], (0.0, 0.0))
    for _, pos, vel in samples:
        vx, vy = vel[0], vel[1]
        if math.hypot(vx, vy) < 1e-9:
            continue
        side = -vx * math.sin(pos[2]) + vy * math.cos(pos[2])   # sideways speed
        assert abs(side) < 1e-9
    for _, pos, vel in samples:
        if abs(vel[2]) > 1e-9:                     # turning: standing still
            assert vel[0] == 0.0 and vel[1] == 0.0


def test_the_track_wheels_turn_exactly_as_far_as_the_belts_run():
    samples, _ = route.drive_samples([(1.5, 0.0)], (0.0, 0.0))
    first, last = samples[0][1], samples[-1][1]
    for k, w in enumerate(tracks.WHEELS, start=3):
        assert last[k] - first[k] == pytest.approx(1.5 / w.radius)     # both belts 1.5 m
    # Turning on the spot: the belts run opposite ways by gauge/2 x angle.
    samples, _ = route.drive_samples([(0.0, 1.0)], (0.0, 0.0))
    first = samples[0][1]
    arc = math.pi / 2 * tracks.GAUGE / 2
    end_turn = next(s for s in samples if s[1][2] == pytest.approx(math.pi / 2))[1]
    for k, w in enumerate(tracks.WHEELS, start=3):
        want = -arc if w.side == 0 else arc                 # left back, right forwards
        assert end_turn[k] - first[k] == pytest.approx(want / w.radius)


def test_wheel_and_turn_speeds_stay_within_the_joint_limits():
    robot = ET.parse(os.path.join(HERE, '..', 'urdf', 'brick_arm.urdf')).getroot()
    limits = {j.get('name'): float(j.find('limit').get('velocity'))
              for j in robot.findall('joint') if j.find('limit') is not None}
    samples, _ = route.drive_samples([(2.0, 0.0), (2.0, 2.0), (0.0, 0.0)], (0.0, 0.0),
                                     speed=route.Speed(base_mm_s=route.MAX_BASE_MM_S))
    for _, pos, vel in samples:
        assert abs(vel[2]) <= limits['chassis_yaw'] + 1e-9
        for k, name in enumerate(route.BASE_JOINTS[3:], start=3):
            assert abs(vel[k]) <= limits[name] + 1e-9
        assert math.hypot(vel[0], vel[1]) <= limits['base_x'] + 1e-9


def test_the_estimate_counts_the_turns():
    lay = L.plan(shape='custom', plan_text=L.plan_encode(L.PLAN_EXAMPLES['Two doors']), rows=2)
    assert len(lay.stations) > 1
    straight = sum(math.dist(a, b) for a, b in zip(lay.stations, lay.stations[1:]))
    assert route.base_time(lay.station_paths[1], lay.stations[0]) > 0
    assert route.estimate(lay) > straight / route.DEFAULT.base


def test_the_map_draws_the_chassis_turned():
    assert G.parse_line('[brick_place]: base at (0.250, 0.250), heading -90 deg') == \
        ('base', 0.25, 0.25, -90.0)
