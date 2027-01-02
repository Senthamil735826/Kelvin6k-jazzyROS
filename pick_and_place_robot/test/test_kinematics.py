"""IK/FK checks. Runs without ROS: python3 -m pytest test/"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from brick_arm import kinematics as k  # noqa: E402
from brick_arm import layout as L  # noqa: E402


def _targets(lay):
    for x, y in lay.supply:
        for z in (L.resting_height(0), lay.travel_z):
            yield (x, y, z, 0.0)
    for s in lay.slots:
        for z in (s.z + L.PLACE_CLEARANCE, lay.travel_z):
            yield (s.x, s.y, z, s.yaw)
    yield (*L.HOME, 0.0)


LAYOUTS = [L.plan(), L.plan(3, 2, 0.925, 0.9, 0, 'stack'),
           L.plan(4, 3, 0.8, 0.7, 20), L.plan(2, 6, 0.8, 0.6, -35)]
TARGETS = [t for lay in LAYOUTS for t in _targets(lay)]


@pytest.mark.parametrize('target', TARGETS)
def test_round_trip_and_limits(target):
    x, y, z, yaw = target
    q = k.inverse(x, y, z, yaw=yaw)  # raises if outside joint limits
    pos, rot = k.forward(q)
    assert max(abs(a - b) for a, b in zip(pos, (x, y, z))) < 1e-9
    assert rot[2][2] == pytest.approx(-1.0, abs=1e-9)  # gripper points down
    # Fingers close across the brick (perpendicular to its long side).
    across = k.finger_axis_heading(q) - (yaw + math.pi / 2)
    assert math.isclose(abs(math.cos(across)), 1.0, abs_tol=1e-9)


@pytest.mark.parametrize('yaw', [-1.2, -0.4, 0.0, 0.7, 1.5])
def test_finger_axis_follows_brick_yaw(yaw):
    q = k.inverse(0.8, 0.3, 0.1, yaw=yaw)
    across = k.finger_axis_heading(q) - (yaw + math.pi / 2)
    assert math.isclose(abs(math.cos(across)), 1.0, abs_tol=1e-9)


def test_out_of_reach():
    with pytest.raises(k.UnreachableError):
        k.inverse(2.0, 0.0, 0.0)
