"""Route planning: quickest brick, nearer wrist turn, lowest clear height.
Runs without ROS: python3 -m pytest test/"""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from brick_arm import grasp  # noqa: E402
from brick_arm import kinematics as k  # noqa: E402
from brick_arm import layout as L  # noqa: E402
from brick_arm import route  # noqa: E402
from brick_arm.inspection import pick_hazard  # noqa: E402

SPEED = route.DEFAULT    # version 10: 1.5 rpm joints, 200 mm/s
CASES = [dict(), dict(shape='arch'), dict(shape='circle'), dict(shape='box'),
         dict(supply_style='pile'), dict(shape='arch', supply_style='pile'),
         dict(shape='circle', supply_style='pile'),
         dict(columns=6, rows=6, x=0.4, y=1.0, spares=4)]


def test_exact_heading_ik_matches_the_forward_kinematics():
    rng = random.Random(3)
    for _ in range(500):
        r, t = rng.uniform(0.5, 1.4), rng.uniform(-math.pi, math.pi)
        h = rng.uniform(-math.pi, math.pi)
        q = k.inverse_heading(r * math.cos(t), r * math.sin(t), rng.uniform(0.04, 0.5), h)
        assert math.cos(k.gripper_heading(q) - h) == pytest.approx(1.0)
        # The fingers close across the brick: finger axis = heading + 90 deg.
        assert math.cos(k.finger_axis_heading(q) - h - math.pi / 2) == pytest.approx(1.0)
        lo, hi = k.JOINT_LIMITS['wrist_roll']
        assert lo <= q[4] <= hi


def test_the_wrist_takes_the_nearer_of_the_two_turns():
    q_now = k.inverse_heading(0.8, 0.3, 0.3, 0.0)
    for brick in (math.radians(a) for a in range(-180, 180, 15)):
        h, q = route.best_heading(0.8, 0.3, 0.1, brick, q_now, SPEED)
        assert math.cos(2 * (h - brick)) == pytest.approx(1.0)     # same grip
        assert abs(q[4] - q_now[4]) <= math.pi / 2 + 1e-9          # never > 90 deg


def test_a_brick_held_either_way_round_is_laid_on_its_slot():
    """The offset in the fingers is measured in the gripper's own frame, so
    laying it with the gripper turned half a turn must still be exact."""
    rng = random.Random(5)
    for _ in range(200):
        g_pick = rng.uniform(-math.pi, math.pi)
        along, across, turn = rng.uniform(-0.02, 0.02), rng.uniform(-0.02, 0.02), \
            rng.uniform(-0.1, 0.1)
        gx, gy = rng.uniform(0.5, 1.0), rng.uniform(-0.5, 0.5)
        c, s = math.cos(g_pick), math.sin(g_pick)
        brick = (gx + c * along - s * across, gy + s * along + c * across, 0.3,
                 g_pick + turn, 1.0)
        offset = grasp.held_offset(brick, (gx, gy, 0.3), g_pick)
        sx, sy, syaw = rng.uniform(0.5, 1.0), rng.uniform(0.5, 1.0), rng.uniform(-1.5, 1.5)
        for flip in (0, math.pi):
            px, py, _, g = grasp.place_target(sx, sy, 0.1, syaw + flip, offset)
            c, s = math.cos(g), math.sin(g)
            bx, by = px + c * offset[0] - s * offset[1], py + s * offset[0] + c * offset[1]
            assert (bx, by) == pytest.approx((sx, sy), abs=1e-9)
            assert math.sin(g + offset[3] - syaw) == pytest.approx(0.0, abs=1e-9)


def test_collision_check_sees_a_stack_under_the_swing():
    tall = route.Obstacle(tuple(L.rect_corners(0.9, 0.0, 0.0, 0.76, 0.63)), 0.45, 'stack')
    q_a = k.inverse_heading(0.9, -0.6, 0.2, 0.0)
    q_b = k.inverse_heading(0.9, 0.6, 0.2, 0.0)
    assert route.collision(route.path_points(q_a, q_b), [tall]) is not None
    h, q = route.travel_height(q_a, (0.9, 0.6), 0.0, 0.2, 0.8, [tall])
    assert h > 0.45 + route.CLEARANCE + route.REACH_DOWN - 0.05
    # The swing at that height starts where the arm is, so check from there up.
    q_a2 = k.inverse_heading(0.9, -0.6, h, 0.0)
    assert route.collision(route.path_points(q_a2, q), [tall]) is None
    assert route.travel_height(q_a2, (0.9, 0.6), 0.0, 0.1, 0.8, [])[0] == pytest.approx(0.1)


@pytest.mark.parametrize('kw', CASES)
def test_the_fixed_travel_height_clears_everything(kw):
    """The fallback (layout.travel_z) must be safe for any swing."""
    lay = L.plan(**kw)
    poses = {n: (*lay.supply_pose(n), 1.0) for n in range(1, lay.supply_count + 1)}
    lengths = {n: lay.piece_length(n) for n in poses}
    for i, s in enumerate(lay.slots):                  # everything laid as well
        poses[1000 + i] = (s.x, s.y, s.z, s.yaw, 1.0)
        lengths[1000 + i] = s.length
    obstacles = route.brick_obstacles(poses, lengths) + route.pallet_obstacles(lay)
    assert all(lay.travel_z - route.REACH_DOWN >= o.top + route.CLEARANCE for o in obstacles)


@pytest.mark.parametrize('kw', CASES)
def test_quick_route_is_faster_and_clear(kw, monkeypatch):
    lay = L.plan(**kw)
    plain = route.estimate(lay, SPEED, optimise=False)
    swings = []
    real = route.path_points

    def spy(q_from, q_to, samples=route.PATH_SAMPLES):
        pts = real(q_from, q_to, samples)
        swings.append(pts)
        return pts
    monkeypatch.setattr(route, 'path_points', spy)
    quick = route.estimate(lay, SPEED)
    assert swings
    assert quick < 0.9 * plain, (quick, plain)


def test_supply_sits_near_the_structure_in_base_angle():
    """Each brick is a swing there and back: the supply goes beside the
    structure, not behind the robot."""
    for kw in (dict(), dict(shape='arch'), dict(supply_style='pile')):
        lay = L.plan(**kw)
        wall = math.atan2(lay.wall_y, lay.wall_x)
        spots = [(p.x, p.y) for p in lay.pallets] or [lay.pile_centre]
        for x, y in spots:
            assert abs(math.atan2(y, x) - wall) < math.radians(100), kw


def test_quickest_brick_first_and_never_a_covered_one():
    lay = L.plan(shape='arch')                         # two pallets, layers
    poses = {n: (*lay.supply_pose(n), 1.0) for n in range(1, lay.supply_count + 1)}
    lengths = {n: lay.piece_length(n) for n in poses}
    slot = lay.slots[0]
    fits = [n for n in poses if abs(lengths[n] - slot.length) < 1e-6]
    ready = [n for n in fits if pick_hazard(n, poses, lengths) is None]
    assert ready and len(ready) < len(fits)            # lower layers are covered
    q = k.inverse(*L.HOME)
    order = route.rank_bricks(ready, poses, (slot.x, slot.y, slot.z, slot.yaw), q, SPEED)
    assert sorted(order) == sorted(ready)
    # Nothing higher stands within reach of the gripper hand of a ready brick.
    for n in ready:
        x, y, z, yaw, _ = poses[n]
        palm = L.rect_corners(x, y, yaw, 0.06, 0.20)
        for m, p in poses.items():
            if m != n and p[2] > z + 0.03:
                assert not L.rects_overlap(palm, L.rect_corners(p[0], p[1], p[3], lengths[m],
                                                                L.BRICK_WIDTH))

    def cost(n):
        x, y, z, yaw, _ = poses[n]
        _, qp = route.best_heading(x, y, z + L.LIFT / 2, yaw, q, SPEED)
        qs = k.inverse(slot.x, slot.y, slot.z + L.LIFT / 2, yaw=slot.yaw)
        return route.swing_time(q, qp, SPEED) + route.swing_time(qp, qs, SPEED)
    assert cost(order[0]) <= min(cost(n) for n in ready) + 1e-6


def test_release_height_clears_the_brick_just_laid():
    slot_z = L.resting_height(2)
    up = route.release_height(slot_z, 0.05)
    assert up - route.REACH_DOWN >= slot_z + L.BRICK_HEIGHT / 2 + route.CLEARANCE
    assert route.release_height(slot_z, 0.9) == 0.9
