"""Shapes, spares, the inspector's checks and the wall_input questions.
Runs without ROS: python3 -m pytest test/"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, ROOT)
from brick_arm import kinematics as k  # noqa: E402
from brick_arm import layout as L  # noqa: E402
from brick_arm import models  # noqa: E402
from brick_arm import route  # noqa: E402
from brick_arm import wall_input  # noqa: E402
from brick_arm.inspection import classify, inspect, near_structure, pick_hazard  # noqa: E402

SHAPES = [
    dict(shape='straight'),
    dict(shape='curve'),
    dict(shape='curve', radius=-1.2),
    dict(shape='curve', columns=4, rows=3, radius=0.6, x=0.6, y=0.7, yaw_deg=-30),
    dict(shape='circle'),
    dict(shape='circle', columns=12, rows=3, bond='stack'),
    dict(shape='circle', columns=16, rows=1, x=0.1, y=-0.1),
    dict(shape='box'),
    dict(shape='box', columns=2, rows=3, x=0.5, y=0.9, yaw_deg=20),
    dict(shape='rectangle'),
    dict(shape='rectangle', columns=3, depth=2, rows=2, x=-0.5, y=0.8, yaw_deg=90),
    dict(shape='rectangle', columns=4, depth=3, rows=2, spares=2),
    dict(shape='arch'),
    dict(shape='arch', columns=5, opening=1, rows=3),
    dict(shape='box', bond='stack'),
    dict(shape='rectangle', bond='stack'),
    dict(shape='straight', supply_spacing=0.30),
    dict(shape='room'),
    dict(shape='room', columns=5, depth=3, rows=3, door=1),
    dict(shape='room', columns=7, depth=4, rows=2, door=3, yaw_deg=10),
]


def corners(s, grow=0.0):
    hl, hw = s.length / 2 + grow, L.BRICK_WIDTH / 2 + grow
    c, n = math.cos(s.yaw), math.sin(s.yaw)
    return [(s.x + u * c - v * n, s.y + u * n + v * c)
            for u, v in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def overlap(a, b):
    """Separating-axis test for two convex quads."""
    for poly in (a, b):
        for i in range(4):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
            ax, ay = y1 - y2, x2 - x1
            pa = [ax * x + ay * y for x, y in a]
            pb = [ax * x + ay * y for x, y in b]
            if max(pa) <= min(pb) or max(pb) <= min(pa):
                return False
    return True


def inside(px, py, s):
    dx, dy = px - s.x, py - s.y
    u = dx * math.cos(s.yaw) + dy * math.sin(s.yaw)
    v = -dx * math.sin(s.yaw) + dy * math.cos(s.yaw)
    return abs(u) <= s.length / 2 + 1e-9 and abs(v) <= L.BRICK_WIDTH / 2 + 1e-9


@pytest.mark.parametrize('kw', SHAPES)
def test_shape_is_buildable(kw):
    lay = L.plan(**kw)
    assert lay.shape == kw['shape']
    courses = {}
    for s in lay.slots:
        courses.setdefault(s.course, []).append(s)
        assert L.MIN_PIECE - 1e-9 <= s.length <= L.BRICK_LENGTH + 1e-9
        assert s.z == pytest.approx(L.resting_height(s.course))
        k.inverse(s.x, s.y, s.z + L.PLACE_CLEARANCE, yaw=s.yaw)
        k.inverse(s.x, s.y, lay.travel_z, yaw=s.yaw)
    assert sorted(courses) == list(range(lay.rows))
    # Pieces in a course never touch (they keep at least most of a joint).
    for pieces in courses.values():
        for i, a in enumerate(pieces):
            for b in pieces[i + 1:]:
                assert not overlap(corners(a, L.JOINT_GAP * 0.4),
                                   corners(b, L.JOINT_GAP * 0.4)), (a, b)
    # Every piece above the bottom course rests on the course below at both
    # ends (in a running bond its middle sits over a joint).
    for c in range(1, lay.rows):
        for s in courses[c]:
            if lay.shape == 'arch':
                break      # corbelled overhangs: see the arch stage tests
            for f in (-0.3, 0.3):
                px = s.x + f * s.length * math.cos(s.yaw)
                py = s.y + f * s.length * math.sin(s.yaw)
                assert any(inside(px, py, b) for b in courses[c - 1]), (s, f)
    # Supply: one brick per piece plus the spares, none on the structure.
    assert lay.supply_count == lay.count + kw.get('spares', L.DEFAULT_SPARES)
    for n, (x, y) in enumerate(lay.supply, start=1):
        assert not any(inside(x, y, s) for s in lay.slots)
        if n > lay.count:
            assert lay.piece_length(n) == L.BRICK_LENGTH


@pytest.mark.parametrize('kw', SHAPES)
def test_world_has_every_supply_brick(kw):
    lay = L.plan(**kw)
    with open(os.path.join(ROOT, 'worlds', 'site.sdf')) as f:
        world = ET.fromstring(models.world_sdf(f.read(), lay)).find('world')
    bricks = [m for m in world.findall('model') if m.get('name', '').startswith('brick_')]
    assert len(bricks) == lay.supply_count
    for n in range(1, lay.supply_count + 1):
        size = world.find(f"model[@name='brick_{n}']/link/collision/geometry/box/size")
        assert float(size.text.split()[0]) == pytest.approx(lay.piece_length(n), abs=1e-4)


def test_circle_geometry():
    lay = L.plan(shape='circle', columns=12, rows=2)
    assert (lay.wall_x, lay.wall_y) == (0.0, 0.0)              # round the robot
    r = [math.hypot(s.x - lay.wall_x, s.y - lay.wall_y) for s in lay.slots]
    assert r == pytest.approx([lay.radius] * len(r))
    a0 = sorted(math.atan2(s.y - lay.wall_y, s.x - lay.wall_x) % (2 * math.pi)
                for s in lay.slots if s.course == 0)
    a1 = sorted(math.atan2(s.y - lay.wall_y, s.x - lay.wall_x) % (2 * math.pi)
                for s in lay.slots if s.course == 1)
    assert a1[0] - a0[0] == pytest.approx(math.pi / 12)       # turned half a brick
    for s in lay.slots:                                        # bricks run round the ring
        radial = math.atan2(s.y - lay.wall_y, s.x - lay.wall_x)
        assert abs(math.cos(s.yaw - radial)) == pytest.approx(0.0, abs=1e-9)


def test_curve_bends_the_right_way():
    def end_vs_middle(radius):
        lay = L.plan(shape='curve', columns=5, radius=radius)
        bottom = [s for s in lay.slots if s.course == 0]
        mid = bottom[len(bottom) // 2]
        return math.hypot(bottom[0].x, bottom[0].y) - math.hypot(mid.x, mid.y)
    assert end_vs_middle(1.0) < end_vs_middle(-1.0)


@pytest.mark.parametrize('columns,depth', [(2, 2), (3, 3), (4, 3), (5, 2)])
def test_box_outline_and_corners(columns, depth):
    lay = L.plan(shape='rectangle', columns=columns, depth=depth, rows=2,
                 x=0.0, y=1.0)
    lx, ly = L.run_length(columns), L.run_length(depth)
    for c in (0, 1):
        pts = [p for s in lay.slots if s.course == c for p in corners(s)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        assert max(xs) - min(xs) == pytest.approx(lx, abs=1e-6)
        assert max(ys) - min(ys) == pytest.approx(ly, abs=1e-6)
    # Corners alternate: the long sides run full length on course 1 only.
    longest = [max(s.length for s in lay.slots if s.course == c and
                   abs(math.sin(s.yaw)) < 1e-6) for c in (0, 1)]
    assert longest[0] == pytest.approx(L.BRICK_LENGTH)


@pytest.mark.parametrize('total', [0.22, 0.445, 0.46, 0.25, 0.3, 0.685, 1.0, 0.07])
def test_fill_run(total):
    pieces = L.fill_run(total)
    used = sum(pieces) + L.JOINT_GAP * (len(pieces) - 1)
    assert used == pytest.approx(total, abs=1e-6)
    assert all(L.MIN_PIECE - 1e-9 <= p <= L.BRICK_LENGTH + 1e-9 for p in pieces)


def test_shape_default_columns():
    for shape, columns in L.SHAPE_COLUMNS.items():
        assert L.plan(shape=shape).columns == columns


# ------------------------------------------------------------- inspector

def test_inspector_classifies_bricks():
    lay = L.plan()
    s = lay.slots[0]
    assert classify(s, (s.x, s.y, s.z, s.yaw, 1.0)) == 'ok'
    assert classify(s, (s.x + 0.003, s.y, s.z, s.yaw + math.pi, 1.0)) == 'ok'
    assert classify(s, (s.x, s.y + 0.03, s.z, s.yaw, 1.0)) == 'misplaced'
    assert classify(s, (s.x, s.y, s.z, s.yaw + math.radians(6), 1.0)) == 'misplaced'
    assert classify(s, (s.x + 0.5, s.y, s.z, s.yaw, 1.0)) == 'missing'
    assert classify(s, (s.x, s.y, s.z, s.yaw, 0.0)) == 'tipped'
    assert classify(s, None) == 'missing'


def test_inspect_report():
    lay = L.plan()
    poses = {n: (s.x, s.y, s.z, s.yaw, 1.0) for n, s in enumerate(lay.slots, start=1)}
    s2 = lay.slots[1]
    poses[2] = (s2.x, s2.y + 0.03, s2.z, s2.yaw + math.radians(4), 1.0)
    rep = inspect(lay, {0: 1, 1: 2, 2: 3}, poses)
    assert (rep['laid'], rep['ok']) == (3, 2)
    (f,) = rep['faults']
    assert (f['slot'], f['brick'], f['kind']) == (1, 2, 'misplaced')
    assert f['offset_mm'] == pytest.approx(30.0, abs=0.1)
    assert f['turn_deg'] == pytest.approx(4.0, abs=0.1)
    assert inspect(lay, {3: 4}, {})['faults'][0]['kind'] == 'missing'


# ------------------------------------------------------------ wall_input

def _conversation(answers):
    """Run wall_input with these answers (version 10.2: no brick question)."""
    it = iter(list(answers))
    out = []
    ask = wall_input.Ask(read=lambda prompt: next(it), write=out.append)
    cmd = wall_input.run(ask, launch=False)
    return cmd, '\n'.join(out)


def _plan_from_command(cmd):
    args = dict(a.split(':=') for a in cmd[4:])
    return L.plan(int(args['wall_columns']), int(args['wall_rows']),
                  float(args['wall_x']), float(args['wall_y']),
                  float(args.get('wall_yaw', 0)), args['wall_bond'], args['wall_shape'],
                  int(args.get('wall_depth', L.DEFAULT_DEPTH)),
                  float(args.get('wall_radius', L.DEFAULT_RADIUS)),
                  int(args.get('spare_bricks', 0)),
                  float(args.get('supply_spacing', 0)),
                  int(args.get('wall_opening', L.DEFAULT_OPENING)),
                  float(args.get('wall_step', L.DEFAULT_STEP)),
                  robot_side=args.get('circle_robot', L.DEFAULT_ROBOT_SIDE),
                  brick=args.get('wall_brick'))


def test_wall_input_defaults():
    # Enter for everything, yes to build, default speed, window, no fault test.
    cmd, text = _conversation([''] * 20)
    assert cmd[:4] == ['ros2', 'launch', 'brick_arm', 'sim.launch.py']
    assert 'wall_shape:=straight' in cmd
    assert 'I need 13 bricks' in text           # 11 pieces + 2 spares
    assert _plan_from_command(cmd) == L.plan()


def test_wall_input_circle_and_retry():
    answers = ['circ', '', '30', '12', '2', '', '',      # circle (robot inside), 30 -> 12
               '', '', '1',                               # bond, spacing, 1 spare
               'y', '1', '', 'n', 'y', 'drop']   # build, 1 rpm, 200 mm/s, no window, fault
    cmd, text = _conversation(answers)
    assert 'enter a whole number' in text
    for arg in ('wall_shape:=circle', 'wall_columns:=12', 'spare_bricks:=1',
                'joint_speed_rpm:=1', 'gui:=false', 'fault_test:=drop'):
        assert arg in cmd
    assert _plan_from_command(cmd) == L.plan(shape='circle', columns=12, spares=1)


def test_wall_input_rejects_unbuildable_then_accepts():
    answers = ['rect', '20', '10', '2', '', '', '', '', '', '',  # 20 x 10 fits nowhere
               '', 'rect', '4', '3', '', '', '', '', '', '', '',  # brick, then 4 x 3
               'y', '', '', '', '']
    cmd, text = _conversation(answers)
    assert "I can't build that" in text
    assert 'wall_depth:=3' in cmd and 'wall_columns:=4' in cmd


def test_finger_check_catches_the_old_box_order():
    """In Gazebo the old order (a short side piece laid before the back
    corner brick) made the open finger land on the side piece."""
    lay = L.plan(shape='box')
    course0 = [s for s in lay.slots if s.course == 0]
    full = [s for s in course0 if abs(s.length - L.BRICK_LENGTH) < 1e-9
            and abs(math.sin(s.yaw)) < 1e-9]           # front and back bricks
    between = [s for s in course0 if s not in full]
    assert L.finger_clash(course0) is None              # the order used now
    assert L.finger_clash(between + full) is not None   # side pieces first: clash


@pytest.mark.parametrize('kw', SHAPES)
def test_fingers_never_hit_laid_bricks(kw):
    assert L.finger_clash(L.plan(**kw).slots) is None


# ---- arch -----------------------------------------------------------------

def _gap_at(lay, course):
    """Free span between the two pieces either side of the middle."""
    c = lay.wall_x
    pieces = [s for s in lay.slots if s.course == course]
    left = max((s.x + s.length / 2 for s in pieces if s.x < c), default=None)
    right = min((s.x - s.length / 2 for s in pieces if s.x > c), default=None)
    if any(s.x - s.length / 2 < c < s.x + s.length / 2 for s in pieces):
        return 0.0
    return right - left


def test_arch_opening_steps_in_and_closes():
    lay = L.plan(shape='arch')
    assert lay.rows == 5 and lay.opening == 2
    gaps = [_gap_at(lay, c) for c in range(lay.rows)]
    assert gaps[0] == pytest.approx(L.run_length(2) + 2 * L.JOINT_GAP)
    for a, b in zip(gaps, gaps[1:4]):
        assert a - b == pytest.approx(2 * lay.step)          # steps in by `step` each side
    assert gaps[-1] <= L.JOINT_GAP + 1e-9       # top course runs straight across


def test_arch_every_build_stage_stands():
    lay = L.plan(shape='arch')
    for n in range(1, lay.count + 1):
        assert L.support_problem(lay.slots[:n]) is None
        assert L.load_problem(lay.slots[:n], lay.wall_yaw) is None


def test_arch_overhang_is_limited():
    lay = L.plan(shape='arch')
    for c in range(1, lay.rows):
        below = [s for s in lay.slots if s.course == c - 1]
        for s in (s for s in lay.slots if s.course == c):
            # every piece is at least partly over something below it
            assert any(abs(s.x - b.x) < (s.length + b.length) / 2 for b in below)


def test_arch_is_flat_bricks_the_gripper_can_hold():
    lay = L.plan(shape='arch')
    assert all(abs(math.sin(s.yaw)) < 1e-9 for s in lay.slots)
    assert all(s.length >= L.MIN_PIECE - 1e-9 for s in lay.slots)
    assert {round(s.z, 4) for s in lay.slots} == {round(L.resting_height(c), 4)
                                                  for c in range(lay.rows)}


def test_arch_with_stack_bond_says_why():
    with pytest.raises(L.LayoutError, match='running'):
        L.plan(shape='arch', bond='stack')


def test_wall_input_arch():
    answers = ['arch', '', '', '', '', '', '', '', '', '', '', '', '', 'y', '', '', '', '']
    cmd, text = _conversation(answers)
    assert 'corbelled' in text and 'not the top-view curve' in text
    assert 'wall_shape:=arch' in cmd and 'wall_opening:=2' in cmd
    assert _plan_from_command(cmd) == L.plan(shape='arch')


# ---- stack bond: every piece whole ----------------------------------------

@pytest.mark.parametrize('kw', [dict(shape='straight', bond='stack'),
                                dict(shape='box', bond='stack'),
                                dict(shape='rectangle', bond='stack'),
                                dict(shape='circle', bond='stack')])
def test_stack_bond_uses_only_whole_bricks(kw):
    lay = L.plan(**kw)
    assert all(abs(s.length - L.BRICK_LENGTH) < 1e-9 for s in lay.slots)
    assert lay.bricks_used == lay.count


def test_running_bond_halves_are_at_the_ends():
    lay = L.plan()
    halves = [s for s in lay.slots if s.is_half]
    assert len(halves) == 2 and all(s.course == 1 for s in halves)
    xs = [s.x for s in lay.slots if s.course == 1]
    assert {min(xs), max(xs)} == {s.x for s in halves}


# ---- supply spacing -------------------------------------------------------

@pytest.mark.parametrize('spacing', [0.24, 0.30, 0.40])
def test_supply_spacing_keeps_bricks_and_fingers_apart(spacing):
    lay = L.plan(supply_spacing=spacing, spares=3, supply_style='grid')
    pts = lay.supply
    d = min(math.dist(a, b) for i, a in enumerate(pts) for b in pts[i + 1:])
    assert d == pytest.approx(spacing)
    poses = {n: (x, y, L.resting_height(0), math.pi / 2, 1.0)
             for n, (x, y) in enumerate(pts, 1)}
    lengths = {n: lay.piece_length(n) for n in poses}
    for n in poses:
        assert pick_hazard(n, poses, lengths) is None


# ---- repair safety --------------------------------------------------------

def _pose(x, y, course=0, yaw=0.0, up=1.0):
    return (x, y, L.resting_height(course), yaw, up)


def test_pick_hazard_flags_unsafe_picks():
    lengths = {1: L.BRICK_LENGTH, 2: L.BRICK_LENGTH}
    assert pick_hazard(1, {1: _pose(0.3, 1.0)}, lengths) is None
    assert 'tipped' in pick_hazard(1, {1: _pose(0.3, 1.0, up=0.5)}, lengths)
    on_top = {1: _pose(0.3, 1.0), 2: _pose(0.35, 1.0, course=1)}
    assert 'resting on' in pick_hazard(1, on_top, lengths)
    beside = {1: _pose(0.3, 1.0), 2: _pose(0.3, 1.11)}      # next to the long side
    assert 'fingers' in pick_hazard(1, beside, lengths)
    in_line = {1: _pose(0.3, 1.0), 2: _pose(0.525, 1.0)}    # end to end, as in a wall
    assert pick_hazard(1, in_line, lengths) is None
    assert 'not seen' in pick_hazard(1, {}, lengths)


def test_near_structure():
    lay = L.plan()
    s = lay.slots[0]
    assert near_structure((s.x, s.y + 0.03, s.z, 0, 1), lay.slots)
    assert not near_structure((lay.supply[0][0], lay.supply[0][1], 0, 0, 1), lay.slots)


# ---- supply areas: full and half bricks apart, in rows and columns --------

ZONE_CASES = [dict(), dict(shape='arch'), dict(shape='box'), dict(shape='rectangle'),
              dict(shape='rectangle', bond='stack'), dict(spares=3),
              dict(supply_spacing=0.30), dict(x=0.5, y=-0.9), dict(shape='circle')]


@pytest.mark.parametrize('kw', ZONE_CASES)
def test_full_and_half_bricks_wait_in_separate_grids(kw):
    lay = L.plan(**kw, supply_style='grid')
    seen = []
    for z in lay.zones:
        assert len(z.cells) == z.rows * z.columns
        assert len(z.bricks) <= len(z.cells) and len(z.bricks) > (z.rows - 1) * z.columns
        xs = sorted({c[0] for c in z.cells})
        ys = sorted({c[1] for c in z.cells})
        assert len(xs) == z.columns and len(ys) == z.rows       # a true grid
        for a, b in zip(xs, xs[1:]):
            assert b - a == pytest.approx(lay.supply_spacing)
        for a, b in zip(ys, ys[1:]):
            assert b - a == pytest.approx(lay.supply_spacing)
        for n in z.bricks:
            kind = L.piece_kind(lay.piece_length(n))
            assert (kind == 'full') == (z.name == 'full')
            assert lay.supply[n - 1] in z.cells
        seen += z.bricks
    assert sorted(seen) == list(range(1, lay.supply_count + 1))
    # Different areas are clearly apart: more than one spacing + ZONE_GAP.
    for i, a in enumerate(lay.zones):
        for b in lay.zones[i + 1:]:
            d = min(math.dist(p, q) for p in a.used for q in b.used)
            assert d >= lay.supply_spacing + L.ZONE_GAP - 1e-9


def test_brick_counts_and_report():
    lay = L.plan(supply_style='grid')
    assert (lay.full_count, lay.half_count, lay.cut_count) == (9, 2, 0)
    text = '\n'.join(L.brick_report(lay))
    assert 'full bricks :   9' in text and 'half bricks :   2' in text
    assert 'BLUE' in text and 'ORANGE' in text and 'rows' in text
    arch = L.plan(shape='arch')
    assert (arch.full_count, arch.half_count, arch.cut_count) == (18, 4, 8)
    assert 'cut pieces  :   8' in '\n'.join(L.brick_report(arch))
    stack = L.plan(bond='stack', supply_style='grid')
    assert (stack.half_count, stack.cut_count) == (0, 0)
    assert [z.name for z in stack.zones] == ['full']


def test_reach_ring_contains_every_supply_spot():
    for kw in ZONE_CASES:
        lay = L.plan(**kw, supply_style='grid')
        r = L.reach_radius(lay.travel_z)
        assert all(math.hypot(x, y) <= r + 1e-9 for x, y in lay.supply)


def test_world_has_ghost_wall_and_zone_pads():
    lay = L.plan(shape='arch', supply_style='grid')
    with open(os.path.join(ROOT, 'worlds', 'site.sdf')) as f:
        world = ET.fromstring(models.world_sdf(f.read(), lay)).find('world')
    names = [m.get('name') for m in world.findall('model')]
    assert 'wall_plan_ghost' in names and 'workspace_reach_ring' in names
    assert 'supply_full_area_1' in names and 'supply_half_area_1' in names


def test_real_speeds_are_the_default():
    """Version 10: joints at 1.5 rpm, straight moves and the base at 200 mm/s
    by default; version 10.3 allows the arm up to 8 rpm and 800 mm/s (the
    base stays at 200 mm/s at most); the launch command names only other speeds."""
    from brick_arm import route
    assert (route.REAL_JOINT_RPM, route.REAL_LINEAR_MM_S, route.REAL_BASE_MM_S) == (1.5, 200, 200)
    assert (route.MAX_JOINT_RPM, route.MAX_LINEAR_MM_S, route.MAX_BASE_MM_S) == (8, 800, 500)
    assert route.DEFAULT == route.Speed(1.5, 200, 200)
    assert abs(route.DEFAULT.joint - 1.5 * 2 * math.pi / 60) < 1e-12
    assert route.Speed(8, 800, 200).problem() is None
    assert route.Speed(8.5, 200, 200).problem() and route.Speed(1.5, 850, 200).problem()
    assert route.Speed(1.5, 200, 550).problem()          # version 11: base up to 500
    cmd, _ = _conversation([''] * 30)
    assert not any('speed' in a for a in cmd)


# ---- wall_gui logic (no window needed) -------------------------------------

def test_wall_gui_values_plan_and_command():
    from brick_arm import wall_gui as G
    vals = G.convert({k: str(v) for k, v in G.defaults().items()})
    lay = G.plan_values(vals)
    assert lay == L.plan()
    assert any('half bricks :   2' in line for line in G.summary(lay))
    cmd = G.command(lay, route.Speed(1.0, 200, 200), gui=False, fault='shift')
    assert cmd[:4] == ['ros2', 'launch', 'brick_arm', 'sim.launch.py']
    for arg in ('joint_speed_rpm:=1', 'gui:=false', 'fault_test:=shift',
                'wall_shape:=straight'):
        assert arg in cmd
    assert _plan_from_command(cmd) == lay
    bad = dict(G.defaults(), columns='2.5')
    with pytest.raises(ValueError, match='whole number'):
        G.convert({k: str(v) for k, v in bad.items()})
    assert G.snap(0.5312) == 0.55 and G.used_by('opening', 'arch')
    assert not G.used_by('opening', 'straight')


# ------------------------------------------------------------ circle round the robot

def test_circle_defaults_to_a_ring_round_the_robot():
    lay = L.plan(shape='circle')
    assert (lay.wall_x, lay.wall_y) == (0.0, 0.0)
    inner = lay.radius - L.BRICK_WIDTH / 2
    for s in lay.slots:
        assert math.hypot(s.x, s.y) == pytest.approx(lay.radius)
    assert inner > L.WALL_MIN_RADIUS
    for p in lay.pallets:                           # the supply stands outside the ring
        for cx, cy in p.corners():
            assert math.hypot(cx, cy) > lay.radius + L.BRICK_WIDTH / 2


@pytest.mark.parametrize('xy', [(0.3, 1.0), (0.6, 0.0), (-0.5, 0.2)])
def test_circle_with_the_robot_outside_is_refused_then_moved_round_it(xy):
    with pytest.raises(L.ReachError) as exc:
        L.plan(shape='circle', columns=14, x=xy[0], y=xy[1])
    assert 'round the robot' in str(exc.value)
    lay, note = L.fit(shape='circle', columns=14, x=xy[0], y=xy[1])
    assert 'Moved the centre' in note
    assert math.hypot(lay.wall_x, lay.wall_y) < lay.radius - L.BRICK_WIDTH / 2


def test_circle_too_small_to_go_round_the_robot():
    L.plan(shape='circle', columns=L.CIRCLE_MIN_COLUMNS)
    with pytest.raises(L.LayoutError) as exc:
        L.plan(shape='circle', columns=L.CIRCLE_MIN_COLUMNS - 1)
    assert 'at least' in str(exc.value)


def test_centre_auto_means_the_shape_default():
    assert L.centre_value('auto') is None and L.centre_value('') is None
    assert L.centre_value('0.4') == 0.4
    assert L.plan(shape='circle', x='auto', y='auto') == L.plan(shape='circle', x=0, y=0)
    assert L.plan(x=None, y=None) == L.plan(x=L.DEFAULT_X, y=L.DEFAULT_Y)


# ------------------------------------------------- circle: robot inside or outside the ring

def _robot_distance(lay):
    return math.hypot(lay.wall_x, lay.wall_y)


def test_circle_robot_inside_is_still_the_default():
    lay = L.plan(shape='circle')
    assert lay.robot_side == 'inside' and (lay.wall_x, lay.wall_y) == (0.0, 0.0)
    assert lay.columns == L.SHAPE_COLUMNS['circle']
    assert lay == L.plan(shape='circle', robot_side='inside')
    assert 'robot inside the ring' in L.describe(lay)


@pytest.mark.parametrize('style', [s for s in L.SUPPLY_STYLES if s != 'tray'])
def test_circle_robot_outside_builds_the_ring_beside_the_robot(style):
    lay = L.plan(shape='circle', robot_side='outside', supply_style=style)
    assert lay.robot_side == 'outside'
    assert (lay.wall_x, lay.wall_y) == L.CIRCLE_OUTSIDE_CENTRE
    assert lay.columns == L.CIRCLE_OUTSIDE_COLUMNS
    # the robot axis is clear outside the ring's outside edge
    assert _robot_distance(lay) > lay.radius + L.BRICK_WIDTH / 2
    assert 'robot outside the ring' in L.describe(lay)


def test_circle_robot_outside_takes_smaller_rings_and_its_own_centre():
    small = L.plan(shape='circle', robot_side='outside', columns=6)
    assert small.count == 12
    lay = L.plan(shape='circle', robot_side='outside', columns=8, x=-0.4, y=0.9)
    assert (lay.wall_x, lay.wall_y) == (-0.4, 0.9)
    with pytest.raises(L.LayoutError):
        L.plan(shape='circle', robot_side='inside', columns=8)


def test_circle_robot_side_is_checked():
    with pytest.raises(L.ReachError, match='should stand outside the circle'):
        L.plan(shape='circle', robot_side='outside', x=0, y=0)
    with pytest.raises(L.ReachError, match='circle_robot:=outside'):
        L.plan(shape='circle', x=0.3, y=1.0)
    with pytest.raises(L.LayoutError, match='circle_robot must be one of'):
        L.plan(shape='circle', robot_side='above')


def test_circle_robot_outside_is_moved_out_of_the_ring():
    lay, note = L.fit(shape='circle', robot_side='outside', x=0.0, y=0.2)
    assert note and 'Moved the centre' in note
    assert lay.robot_side == 'outside'
    assert _robot_distance(lay) > lay.radius + L.BRICK_WIDTH / 2
    inside, _ = L.fit(shape='circle', x=0.3, y=1.0)
    assert inside.robot_side == 'inside' and _robot_distance(inside) < inside.radius


def test_circle_footprint_follows_the_robot_side():
    out = L.footprint(shape='circle', robot_side='outside')
    assert out and all(p[-1] for p in out)
    wrong = L.footprint(shape='circle', robot_side='outside', x=0, y=0)
    assert wrong and not any(p[-1] for p in wrong)
    assert all(p[-1] for p in L.footprint(shape='circle'))


def test_wall_input_circle_with_the_robot_outside():
    answers = ['circle', 'outside', '', '', '', '',      # robot outside, default size/place
               '', '', '',                                # bond, supply, spares
               'y', '', '', '', '']
    cmd, text = _conversation(answers)
    assert 'built beside the robot' in text
    assert 'circle_robot:=outside' in cmd
    assert 'wall_columns:=10' in cmd
    lay = _plan_from_command(cmd)
    assert lay.robot_side == 'outside'
    assert _robot_distance(lay) > lay.radius + L.BRICK_WIDTH / 2


def test_launch_arguments_name_the_robot_side_only_when_outside():
    inside = wall_input.launch_arguments(L.plan(shape='circle'), {})
    assert not any(a.startswith('circle_robot') for a in inside)
    outside = wall_input.launch_arguments(L.plan(shape='circle', robot_side='outside'), {})
    assert 'circle_robot:=outside' in outside


@pytest.mark.parametrize('kw', SHAPES)
def test_every_shape_is_described_and_reported(kw):
    """Every shape the launch file accepts can be described and reported
    (the launch file prints both before Gazebo starts)."""
    for style in L.SUPPLY_STYLES:
        try:
            lay = L.plan(supply_style=style, **kw)
        except L.LayoutError:
            continue
        assert lay.shape in L.describe(lay)
        assert L.brick_report(lay)


@pytest.mark.parametrize('door', [1, 2, 3])
def test_room_has_a_doorway_through_every_course_with_bonded_jambs(door):
    """A room: four walls with tied corners and a doorway `door` bricks wide
    in the middle of the side facing the robot (-y at heading 0), open to the
    top; beside it the courses step half a brick (a bonded jamb)."""
    lay = L.plan(shape='room', columns=7, depth=4, rows=4, door=door, x=0.2, y=1.1)
    assert lay.shape == 'room' and lay.door == door and lay.bond == 'running'
    width = L.door_width(door)
    front_y = min(s.y for s in lay.slots)
    front = [s for s in lay.slots if abs(s.y - front_y) < 1e-6]
    jambs = []
    for c in range(lay.rows):
        run = sorted((s for s in front if s.course == c), key=lambda s: s.x)
        edges = [(s.x - s.length / 2, s.x + s.length / 2) for s in run]
        # The doorway: nothing between the jambs in any course.
        left = max(hi for lo, hi in edges if hi <= lay.wall_x + 1e-6)
        right = min(lo for lo, hi in edges if lo >= lay.wall_x - 1e-6)
        assert right - left == pytest.approx(width, abs=1e-6)
        assert (left + right) / 2 == pytest.approx(lay.wall_x, abs=1e-6)
        jambs.append(run[[hi for lo, hi in edges].index(left)].length)
    # Jamb pieces alternate whole / half course by course.
    assert jambs[0::2] == pytest.approx([L.BRICK_LENGTH] * len(jambs[0::2]))
    assert jambs[1::2] == pytest.approx([L.HALF_LENGTH] * len(jambs[1::2]))
    # Nothing at all in the doorway, at any height.
    for s in lay.slots:
        hl = s.length / 2
        xs = (s.x - hl * abs(math.cos(s.yaw)) - L.BRICK_WIDTH / 2 * abs(math.sin(s.yaw)),
              s.x + hl * abs(math.cos(s.yaw)) + L.BRICK_WIDTH / 2 * abs(math.sin(s.yaw)))
        if abs(s.y - front_y) < L.BRICK_WIDTH:
            assert xs[1] <= lay.wall_x - width / 2 + 1e-6 or xs[0] >= lay.wall_x + width / 2 - 1e-6


def test_room_inputs_are_checked():
    with pytest.raises(L.LayoutError, match='running bond'):
        L.plan(shape='room', bond='stack')
    with pytest.raises(L.LayoutError, match='doorway'):
        L.plan(shape='room', columns=5, door=3)
    lay = L.plan(shape='house')                 # another name for a room
    assert lay.shape == 'room' and lay.depth == L.SHAPE_DEPTH['room']
