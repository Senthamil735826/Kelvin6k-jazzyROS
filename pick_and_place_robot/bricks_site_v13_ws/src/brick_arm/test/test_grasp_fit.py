"""Gripper alignment, grasp checks, moving a structure into reach, the
rotated-supply test and the window's log reading. Runs without ROS."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from brick_arm import grasp as G  # noqa: E402
from brick_arm import kinematics as k  # noqa: E402
from brick_arm import layout as L  # noqa: E402
from brick_arm import models  # noqa: E402
from brick_arm import wall_gui  # noqa: E402
from brick_arm import wall_input  # noqa: E402

TRAVEL = 0.30
Z = L.resting_height(0)


# ------------------------------------------------------------ grasp

@pytest.mark.parametrize('deg', [0, 30, 75, 90, -45, -75, 120, 255])
def test_gripper_lines_up_with_a_turned_brick(deg):
    g, why = G.plan_grasp((0.6, -0.6, Z, math.radians(deg), 1.0), TRAVEL)
    assert why is None
    # Same heading as the brick (a brick looks the same turned 180 deg).
    assert abs(G.wrap_heading(g.yaw - math.radians(deg))) < 1e-9
    assert -math.pi / 2 <= g.yaw < math.pi / 2
    # Straight down: grip, hover and above share x, y.
    assert g.grip[:2] == g.hover[:2] == g.above[:2] == (0.6, -0.6)
    assert g.hover[2] == pytest.approx(Z + G.HOVER) and g.above[2] == TRAVEL
    # The arm really reaches it with that wrist angle.
    q = k.inverse(*g.grip, yaw=g.yaw)
    (x, y, z), rot = k.forward(q)
    assert math.hypot(x - 0.6, y + 0.6) < 1e-3 and z == pytest.approx(Z, abs=1e-3)
    assert rot[2][2] == pytest.approx(-1.0, abs=1e-6)            # pointing straight down
    hand_x = math.atan2(rot[1][0], rot[0][0])                     # along the brick
    assert abs(G.wrap_heading(hand_x - math.radians(deg))) < 1e-6


def test_grasp_note_says_what_it_saw_and_did():
    g, _ = G.plan_grasp((0.6, -0.6, Z, math.radians(75), 1.0), TRAVEL, planned_xy=(0.6, -0.61))
    assert 'turned 75.0 deg' in g.note and '10 mm from its supply spot' in g.note
    assert 'gripper turned to 75.0 deg' in g.note


def test_tipped_or_unreachable_brick_is_refused():
    g, why = G.plan_grasp((0.6, -0.6, Z, 0.0, math.cos(math.radians(30))), TRAVEL)
    assert g is None and 'tipped over' in why
    g, why = G.plan_grasp((3.0, 0.0, Z, 0.0, 1.0), TRAVEL)
    assert g is None and 'out of reach' in why


def test_moved_detects_a_nudge():
    a = (0.6, -0.6, Z, 0.0, 1.0)
    assert not G.moved(a, (0.602, -0.6, Z, math.radians(1), 1.0))
    assert G.moved(a, (0.61, -0.6, Z, 0.0, 1.0))
    assert G.moved(a, (0.6, -0.6, Z, math.radians(5), 1.0))
    assert not G.moved(a, (0.6, -0.6, Z, math.pi, 1.0))     # same brick, end for end


@pytest.mark.parametrize('along,across,turn_deg', [(0.0, 0.0, 0.0), (0.012, -0.004, 3.0),
                                                   (-0.02, 0.006, -7.0)])
def test_offset_in_the_fingers_is_corrected_when_laid(along, across, turn_deg):
    gyaw = math.radians(40)
    c, s = math.cos(gyaw), math.sin(gyaw)
    grip = (0.5, 0.7, 0.30)
    brick = (grip[0] + c * along - s * across, grip[1] + s * along + c * across, 0.29,
             gyaw + math.radians(turn_deg), 1.0)
    off = G.held_offset(brick, grip, gyaw)
    assert off == pytest.approx((along, across, -0.01, math.radians(turn_deg)))
    # Put the gripper where place_target says: the brick lands on the slot.
    sx, sy, sz, syaw = 0.9, 0.3, 0.1, math.radians(-20)
    gx, gy, gz, gy_aw = G.place_target(sx, sy, sz, syaw, off)
    c, s = math.cos(gy_aw), math.sin(gy_aw)
    lands = (gx + c * along - s * across, gy + s * along + c * across, gz + off[2],
             gy_aw + off[3])
    assert lands == pytest.approx((sx, sy, sz, syaw))
    assert G.place_target(sx, sy, sz, syaw, None) == (sx, sy, sz, syaw)


def test_a_bad_grasp_is_not_trusted():
    assert G.held_offset((0.55, 0.7, 0.3, 0.0, 1.0), (0.5, 0.7, 0.3), 0.0) is None
    assert G.held_offset((0.5, 0.7, 0.3, math.radians(20), 1.0), (0.5, 0.7, 0.3), 0.0) is None


# ------------------------------------------------------------ rotated supply

def test_rotated_supply_turns_brick_1_by_75_deg_without_touching():
    lay = L.plan(supply_style='grid')
    poses = models.disturbed_supply(lay)
    assert len(poses) == lay.supply_count
    assert math.degrees(poses[0][2]) == pytest.approx(75.0)
    for n, (x, y, yaw) in enumerate(poses, start=1):
        sx, sy = lay.supply[n - 1]
        assert math.hypot(x - sx, y - sy) <= 0.0215
        g, why = G.plan_grasp((x, y, Z, yaw, 1.0), TRAVEL, (sx, sy))
        assert why is None, (n, why)
    bodies = [L.rect_corners(x, y, yaw, lay.piece_length(n), L.BRICK_WIDTH)
              for n, (x, y, yaw) in enumerate(poses, start=1)]
    for i in range(len(bodies)):
        for j in range(i + 1, len(bodies)):
            assert not L.rects_overlap(bodies[i], bodies[j]), (i + 1, j + 1)


def test_rotated_supply_world_spawns_turned_bricks():
    lay = L.plan(supply_style='grid')
    base = models.WORLD_PLACEHOLDER.join(['<sdf><world name="w">', '</world></sdf>'])
    plain = models.world_sdf(base, lay)
    turned = models.world_sdf(base, lay, supply_test='rotated')
    assert plain != turned
    x, y, yaw = models.disturbed_supply(lay)[0]
    assert f'<pose>{x:.4f} {y:.4f} {Z:.4f} 0 0 {yaw:.6f}</pose>' in turned
    assert f'{yaw:.6f}' == f'{math.radians(75):.6f}'


# ------------------------------------------------------------ reach and fit

def test_reach_band_matches_the_arm():
    near, far = L.reach_band(Z)
    assert near < 0.2 and 1.88 < far < 1.95
    k.inverse(far - 0.01, 0.0, Z, yaw=0.0)
    with pytest.raises(k.UnreachableError):
        k.inverse(far + 0.02, 0.0, Z, yaw=0.0)


def test_square_and_ring_are_aliases():
    assert L.plan(shape='square') == L.plan(shape='box')
    assert L.plan(shape='ring') == L.plan(shape='circle')


@pytest.mark.parametrize('kw', [dict(shape='circle', columns=14, x=0.3, y=1.0),
                                dict(shape='circle', columns=12, x=0.5, y=0.0),
                                dict(shape='box', columns=6),
                                dict(shape='straight', columns=14, rows=2, bond='stack')])
def test_out_of_reach_structures_are_moved_into_reach(kw):
    with pytest.raises(L.ReachError) as exc:
        L.plan(**kw)
    msg = str(exc.value)
    assert 'reach' in msg or 'robot' in msg or 'room' in msg
    lay, note = L.fit(**kw)
    assert note and 'Moved the centre to' in note
    assert lay.count == L.plan(**{**kw, 'x': lay.wall_x, 'y': lay.wall_y,
                                  'yaw_deg': math.degrees(lay.wall_yaw)}).count
    for s in lay.slots:
        k.inverse(s.x, s.y, s.z + L.PLACE_CLEARANCE, yaw=s.yaw)
    # Flat on the ground: course 0 rests on the ground, each course on the last.
    assert min(s.z for s in lay.slots) == pytest.approx(Z)
    assert {s.course for s in lay.slots} == set(range(lay.rows))


def test_ten_by_two_stack_is_ten_directly_above_ten():
    lay, _ = L.fit(shape='straight', columns=10, rows=2, bond='stack')
    c0 = sorted((s for s in lay.slots if s.course == 0), key=lambda s: s.x)
    c1 = sorted((s for s in lay.slots if s.course == 1), key=lambda s: s.x)
    assert len(c0) == len(c1) == 10
    for a, b in zip(c0, c1):
        assert (b.x, b.y, b.yaw) == pytest.approx((a.x, a.y, a.yaw))
        assert b.z > a.z


def test_buildable_structure_is_left_where_asked():
    lay, note = L.fit()
    assert note is None and lay == L.plan()


def test_too_big_says_how_many_fit():
    with pytest.raises(L.LayoutError) as exc:
        L.fit(shape='rectangle', columns=20, depth=10, supply_style='grid')
    assert not isinstance(exc.value, L.ReachError) or 'most that' in str(exc.value)
    assert 'the most that fits is' in str(exc.value)


# ------------------------------------------------------------ wall_input offers the move

def test_wall_input_offers_to_move_a_circle_into_reach():
    answers = ['circle', '', '14', '2', '0.3', '1.0', '', '', '',   # a ring
               'y',                                         # move it there
               'y', '', '', '', '']
    it = iter(answers)
    out = []
    ask = wall_input.Ask(read=lambda prompt: next(it), write=out.append)
    cmd = wall_input.run(ask, launch=False)
    text = '\n'.join(out)
    assert "I can't build that where you asked" in text and 'It fits if' in text
    args = dict(a.split(':=') for a in cmd[4:])
    lay = L.plan(shape='circle', columns=14, rows=2, x=float(args['wall_x']),
                 y=float(args['wall_y']))
    assert lay.count == 28


# ------------------------------------------------------------ the window's log reading

def test_gui_reads_progress_and_grasp_lines():
    ev = wall_gui.parse_line('[brick_place]: [3/20] brick 3 placed 0.4 mm and 0.1 deg from it')
    assert ev == ('placed', 3, 20, 0.4, 3, None)
    ev = wall_gui.parse_line('[brick_place]: [3/20] slot 7: brick 9 placed 0.4 mm and 0.1 deg')
    assert ev == ('placed', 3, 20, 0.4, 9, 6)
    ev = wall_gui.parse_line('[brick_place]: brick 1 (try 1/3): lies at (-0.611, -0.744) '
                             'turned 74.4 deg, 15 mm from its supply spot -> gripper ...')
    assert ev[0] == 'working' and '74.4 deg' in ev[1]
    assert wall_gui.parse_line('[brick_place]: STOPPED - needs attention: brick 4 tipped')[0] \
        == 'stopped'
    assert wall_gui.parse_line('nothing interesting') is None


def test_gui_course_and_piece_text():
    lay = L.plan(shape='straight', columns=10, rows=2, bond='stack', x=0.25, y=0.9)
    lines = wall_gui.course_lines(lay)
    assert lines[0].startswith('course 1: 10 pieces') and lines[1].startswith('course 2: 10')
    info = wall_gui.slot_info(lay, 0)
    assert 'course 1' in info and 'heading' in info and 'from the robot' in info
    cmd = wall_gui.command(lay, gui=False, supply_test='rotated')
    assert 'supply_test:=rotated' in cmd and 'auto_fit:=false' in cmd


def test_footprint_marks_the_pieces_out_of_reach():
    asked = L.footprint(shape='box', columns=6, rows=2)
    assert len(asked) == 48
    assert any(not ok for *_, ok in asked) and any(ok for *_, ok in asked)
    lay, _ = L.fit(shape='box', columns=6, rows=2)
    moved = L.footprint(shape='box', columns=6, rows=2, x=lay.wall_x, y=lay.wall_y,
                        yaw_deg=math.degrees(lay.wall_yaw))
    assert all(ok for *_, ok in moved)
    # A ring with the robot outside it is wrong everywhere: the robot must be inside.
    asked = L.footprint(shape='circle', columns=16, rows=2, x=0.3, y=1.0)
    assert len(asked) == 32 and not any(ok for *_, ok in asked)
    lay, _ = L.fit(shape='circle', columns=16, rows=2, x=0.3, y=1.0)
    assert math.hypot(lay.wall_x, lay.wall_y) < lay.radius - L.BRICK_WIDTH / 2
    moved = L.footprint(shape='circle', columns=16, rows=2, x=lay.wall_x, y=lay.wall_y)
    assert all(ok for *_, ok in moved)
    assert L.footprint(shape='nonsense') == []


# ------------------------------------------------------------ dragging on the map

def test_drag_handles_move_turn_and_resize():
    vals = wall_gui.convert(wall_gui.defaults())
    h = wall_gui.handles(vals)
    assert h['move'] == (vals['x'], vals['y']) and 'turn' in h and 'size' in h
    # Drag the size square further out: more bricks per course; back in: fewer.
    bigger = wall_gui.handles(dict(vals, columns=8))['size']
    assert wall_gui.drag_update(vals, 'size', *bigger) == {'columns': 8}
    smaller = wall_gui.handles(dict(vals, columns=2))['size']
    assert wall_gui.drag_update(vals, 'size', *smaller) == {'columns': 2}
    # Drag the turn dot round the centre: the heading follows (5 deg steps).
    cx, cy = vals['x'], vals['y']
    for deg in (0, 30, -45, 90):
        a = math.radians(deg + 90)
        got = wall_gui.drag_update(vals, 'turn', cx + 0.3 * math.cos(a), cy + 0.3 * math.sin(a))
        assert got == {'yaw_deg': pytest.approx(deg)}
    # Drag the structure by a piece: it keeps the point that was grabbed.
    got = wall_gui.drag_update(vals, 'move', 0.62, 0.81, grab=(0.12, -0.04))
    assert got == {'x': 0.5, 'y': 0.85}
    assert wall_gui.handle_at(vals, *h['size'], 0.02) == 'size'
    assert wall_gui.handle_at(vals, cx + 0.3, cy - 0.3, 0.02) is None


def test_dragging_a_circle_resizes_the_ring_round_the_robot():
    vals = dict(wall_gui.convert(wall_gui.defaults()), shape='circle', x=0.0, y=0.0)
    h = wall_gui.handles(vals)
    assert 'turn' not in h                    # a ring has no heading
    for columns in (12, 16):
        target = wall_gui.handles(dict(vals, columns=columns))['size']
        got = wall_gui.drag_update(vals, 'size', *target)
        assert got == {'columns': columns}
        lay = L.plan(shape='circle', columns=columns)
        assert math.hypot(lay.wall_x, lay.wall_y) < lay.radius     # robot inside
    # Never smaller than a ring the arm can build round itself.
    assert wall_gui.drag_update(vals, 'size', 0.2, 0.0) == {'columns': L.CIRCLE_MIN_COLUMNS}


def test_window_offers_the_robot_side_for_a_circle_only():
    assert wall_gui.used_by('robot_side', 'circle')
    assert not wall_gui.used_by('robot_side', 'straight')
    assert wall_gui.defaults()['robot_side'] == 'inside'
    assert wall_gui.size_columns('circle') == L.CIRCLE_MIN_COLUMNS
    assert wall_gui.size_columns('circle', 'outside') == L.CIRCLE_OUTSIDE_MIN_COLUMNS
    vals = wall_gui.convert(dict(wall_gui.defaults(), shape='circle', robot_side='outside',
                                 x=0.3, y=1.0))
    lay = wall_gui.plan_values(vals)
    assert lay.robot_side == 'outside' and lay.columns == L.CIRCLE_OUTSIDE_COLUMNS
    # the orange square shrinks an outside ring below the inside minimum
    h = wall_gui.handles(vals)
    smaller = wall_gui.drag_update(vals, 'size', h['size'][0] - 0.12, h['size'][1])
    assert L.CIRCLE_OUTSIDE_MIN_COLUMNS <= smaller['columns'] < L.CIRCLE_OUTSIDE_COLUMNS


def test_window_hides_fields_the_structure_does_not_use():
    assert wall_gui.shown('opening', 'arch', 'pile')
    assert not wall_gui.shown('opening', 'straight', 'pile')
    assert not wall_gui.shown('yaw_deg', 'circle', 'pallet')        # a ring has no heading
    assert wall_gui.shown('supply_spacing', 'straight', 'grid')
    assert not wall_gui.shown('supply_spacing', 'straight', 'pile')
    every = {f[0] for f in wall_gui.FIELDS} | {'fast_sim', 'auto_move', 'speed', 'start'}
    assert set(wall_gui.FIELD_HELP) == every   # help for each


def test_checks_run_in_the_background_and_old_answers_are_dropped():
    """Dragging asks for many checks; only the newest one's answer is shown,
    and an input seen before is answered at once from the cache."""
    import threading
    import time
    gate = threading.Event()
    calls = []

    def work(vals):
        calls.append(vals['x'])
        gate.wait(5)                       # a slow check
        return wall_gui.Check('READY', f"x={vals['x']}")

    p = wall_gui.Planner(work)
    assert not p.request({'x': 1.0})
    end = time.time() + 5                  # the check of 1.0 has begun (else the
    while not calls and time.time() < end:  # thread may start with 2.0: a race
        time.sleep(0.005)                  # in this test, not in the window)
    assert calls == [1.0]
    assert not p.request({'x': 2.0})
    assert not p.request({'x': 3.0})       # 2.0 is skipped: never worked out
    assert p.latest() is None              # still working, the window isn't blocked
    gate.set()
    got, end = None, time.time() + 5
    while got is None and time.time() < end:
        time.sleep(0.01)
        got = p.latest()
    assert got.text == 'x=3.0'             # an older answer (if worked out) is dropped
    assert 2.0 not in calls and calls[-1] == 3.0
    assert p.request({'x': 3.0})           # seen before: ready at once from the cache
    assert p.latest().text == 'x=3.0'
    assert calls.count(3.0) == 1


def test_window_check_reports_ready_out_of_reach_and_errors():
    vals = wall_gui.convert(wall_gui.defaults())
    ok = wall_gui.evaluate(vals)
    assert ok.status == 'READY' and ok.lay is not None and ok.fitted is None
    far = wall_gui.evaluate(dict(vals, x=1.8, y=1.2))
    assert far.status == "CAN'T BUILD HERE" and far.fitted is not None and far.lay is None
    bad = wall_gui.evaluate(dict(vals, columns=40))
    assert bad.status == "CAN'T BUILD" and bad.lay is None and bad.fitted is None
