"""Version 13: the bricks ride on a tray on the robot (a custom shape is
built from wherever the robot starts; an empty tray stops the robot with
LOAD THE TRAY), custom shapes with up to 22 corners, and a floor plan
picture uploaded in the window becomes the custom shape."""

import math
import os
import xml.etree.ElementTree as ET

import pytest

from brick_arm import drive, floor_plan, models, move_base, route, stations
from brick_arm import layout as L
from brick_arm import wall_gui as G

BRICK = 'uk'          # conftest.py: the standard brick the window and the launch use
HERE = os.path.dirname(__file__)
PKG = os.path.join(HERE, '..')
SAMPLES = os.path.join(PKG, 'docs', 'samples')
HOUSE_PICTURE = os.path.join(SAMPLES, 'smallhouse01.jpg')
NOTCH_PICTURE = os.path.join(SAMPLES, 'notch_outline.png')

TWENTY = ('-3,-2; -2,-2; -2,-1; -1,-1; -1,-2; 1,-2; 1,-1; 2,-1; 2,-2; 3,-2; '
          '3,2; 2,2; 2,1; 1,1; 1,2; -1,2; -1,1; -2,1; -2,2; -3,2')
TWENTY_TWO = ('-3,-2; -2,-2; -2,-1; -1,-1; -1,-2; 1,-2; 1,-1; 2,-1; 2,-2; 3,-2; '
              '3,0; 3.5,0; 3.5,1; 3,1; 3,2; 1,2; 1,1; -1,1; -1,2; -2,2; -2,1.5; -3,1.5')
# The house that could not be built with pallets in 12 (no room for them).
USER_HOUSE = '3.1,1.5; -5,1.5; -5,-0.7; -1.9,-0.7; -1.9,-1.85; 3.1,-1.85'


# ------------------------------------------------- more corners

def test_a_custom_shape_can_have_22_corners():
    assert L.CUSTOM_MAX_POINTS == 22
    for pts in (TWENTY, TWENTY_TWO):
        lay = L.plan(shape='custom', points=pts, door=4, door_wall=5, supply_style='tray')
        assert len(lay.points) == len(L.parse_points(pts))
        assert lay.count > 100
    too_many = TWENTY_TWO + '; -3.5,1.5; -3.5,0.5'
    with pytest.raises(L.LayoutError, match='at most 22 corners'):
        L.custom_geometry(too_many)


# ------------------------------------------------- the tray on the robot

def test_the_tray_holds_two_bricks_across_six_high_behind_the_arm():
    assert L.tray_capacity() == 12
    cells = L.tray_cells()
    assert len(cells) == 12
    assert [c[2] for c in cells] == sorted(c[2] for c in cells)      # bottom layer first
    for x, y, z in cells:
        assert x == L.TRAY_X
        # the arm can pick every brick on it (and lift it to the travel height)
        for h in (z, z + L.PICK_HOVER, L.tray_top_z() + 0.3):
            assert L._reachable(x, y, h, L.TRAY_YAW)
    # the robot's footprint covers the tray
    assert stations.BASE_RADIUS >= L.tray_radius()


def test_the_brick_needed_first_goes_on_top():
    spots = L.tray_spots([5, 6, 7])
    assert spots == {7: 0, 6: 1, 5: 2}
    assert L.tray_spots([9], free=[4, 7]) == {9: 4}
    with pytest.raises(L.LayoutError):
        L.tray_spots([1, 2, 3], free=[0, 1])


def test_the_house_without_room_for_pallets_is_built_with_the_tray():
    """12 said CAN'T BUILD for this house after minutes of searching (no room
    for a pallet next to the robot); with the bricks on the robot it plans,
    from where it stands."""
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    assert lay.supply_style == 'tray'
    assert len(lay.tray) == L.tray_capacity()
    # the first bricks lie on the tray, at the start, as the robot stands
    cells = L.tray_cells()
    for k, n in enumerate(lay.tray):
        x, y, z, yaw = lay.supply_pose(n)
        cx, cy, cz = cells[k]
        assert (x, y) == pytest.approx((stations.START[0] + cx, stations.START[1] + cy))
        assert z == pytest.approx(cz)
        assert yaw == pytest.approx(L.TRAY_YAW)
    # the rest wait on delivery pallets outside the barrier
    rest = [n for p in lay.pallets for n in p.bricks]
    assert sorted(rest + list(lay.tray)) == list(range(1, lay.supply_count + 1))
    for p in lay.pallets:
        assert p.y == L.DEPOT_Y and abs(p.y) > stations.WORK_CELL


def test_tray_is_for_custom_shapes_only():
    with pytest.raises(L.LayoutError, match='custom shapes'):
        L.plan(shape='straight', supply_style='tray')


def test_the_route_estimate_works_with_the_tray():
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    t = route.estimate(lay, route.DEFAULT)
    assert 0 < t < 1e6
    assert route.estimate(lay, route.DEFAULT, False) >= t * 0.8


def test_tray_locks_and_their_topics_only_with_the_tray():
    with open(os.path.join(PKG, 'urdf', 'brick_arm.urdf')) as f:
        base = f.read()
    plain = models.robot_urdf(base, '/c.yaml', 3)
    tray = models.robot_urdf(base, '/c.yaml', 3, tray=True)
    assert 'tray_attach' not in plain
    assert tray.count('<parent_link>chassis</parent_link>') == 3
    assert models.tray_attach_topic(2) in tray and models.tray_detach_topic(2) in tray
    args = models.bridge_arguments(3, tray=True)
    assert any(a.startswith('/brick_3/tray_detach@') for a in args)
    assert not any('tray' in a for a in models.bridge_arguments(3))


def test_the_urdf_has_the_tray_board_on_the_chassis():
    robot = ET.fromstring(open(os.path.join(PKG, 'urdf', 'brick_arm.urdf')).read())
    chassis = next(link for link in robot.findall('link') if link.get('name') == 'chassis')
    board = next(c for c in chassis.findall('collision') if c.get('name') == 'tray_board')
    x, _, z = (float(v) for v in board.find('origin').get('xyz').split())
    thick = float(board.find('geometry/box').get('size').split()[2])
    assert x == pytest.approx(L.TRAY_X)
    assert z + thick / 2 == pytest.approx(L.TRAY_TOP)


def test_loaded_is_a_drive_word():
    assert drive.parse('loaded') == ('loaded', None)
    assert move_base.parse_serve_line('drive loaded', None)[0] == ('drive', 'loaded')


class _FakeTray:
    """Just enough of BrickPlacer for the tray methods."""

    def __init__(self, lay, auto=True, stuck=()):
        from brick_arm.brick_place import BrickPlacer as B
        self.layout = self.world = lay
        self.tray_mode, self.auto_move = True, auto
        self.tray = dict(enumerate(lay.tray))
        self.depot = [n for p in lay.pallets for n in p.bricks]
        self.anchored = set(range(1, lay.supply_count + 1)) - set(lay.tray)
        self.stuck = set(stuck)        # bricks the pallet anchor will not let go
        self.poses = {}
        self.sent = []
        self.lines = []
        self.flags = {'tray_loaded': False}
        mk = (lambda kind, n: type('P', (), {
            'publish': lambda _s, _m: self.sent.append((kind, n))})())
        ns = range(1, lay.supply_count + 1)
        self.free_pubs = {n: mk('free', n) for n in ns}
        self.tray_attach_pubs = {n: mk('tray_attach', n) for n in ns}
        self.tray_detach_pubs = {n: mk('tray_detach', n) for n in ns}
        self.move_pub = type('P', (), {'publish': lambda _s, m: None})()
        self.teleported = []
        for name in ('free', '_tray_spot', '_tray_attach', 'tray_has_brick_for', 'load_tray',
                     '_fits', '_in_reach', 'load_start_tray', '_site_pose'):
            setattr(self, name, getattr(B, name).__get__(self))
        cells = L.tray_cells()
        for spot, n in self.tray.items():
            x, y, z = cells[spot]
            self.poses[n] = (x, y, z, L.TRAY_YAW, 1.0)

    def brick_pose(self, n, timeout=0, fresh=False):
        """Like the node: seen from where the base stands (poses are kept in
        site coordinates)."""
        p = self.poses.get(n)
        if p is None:
            return None
        return (p[0] - self.base_xy[0], p[1] - self.base_xy[1]) + tuple(p[2:])

    @property
    def base(self):
        return self.base_xy

    def _sleep(self, _s):
        pass

    def _take_flag(self, name):
        got, self.flags[name] = self.flags[name], False
        return got

    def set_gripper(self, _o):
        pass

    def move_to(self, *_a):
        pass

    def square_up(self):
        pass

    base_xy = (0.0, 0.0)

    def measured_base(self):
        return self.base_xy

    def _teleport(self, n, x, y, z, yaw):
        self.teleported.append((n, x, y, z))
        if n not in self.stuck:            # it lands there (else the anchor holds it)
            self.poses[n] = (x, y, z - 0.002, yaw, 1.0)
        return True

    def get_logger(self):
        fake = self

        class Log:
            def info(self, m):
                fake.lines.append(('info', m))

            def warn(self, m):
                fake.lines.append(('warn', m))

            def error(self, m):
                fake.lines.append(('error', m))
        return Log()


def test_picking_a_brick_releases_it_from_the_tray():
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay)
    top = lay.tray[-1]
    assert f._in_reach(top, {})
    assert not f._in_reach(f.depot[0], {})          # still at the delivery pallets
    f.free(top)
    assert ('tray_detach', top) in f.sent
    assert ('free', top) not in f.sent              # never held by the anchor
    assert f._tray_spot(top) is None


def test_bricks_that_start_on_the_tray_have_no_anchor_joint():
    """Held by the anchor and locked to the robot at once, a brick joins the
    robot to a fixed point (Gazebo welds them): the first Gazebo run of 13
    stalled like that. So the tray bricks are never anchored."""
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    anchor = models.anchor_model(lay.supply_count, lay.tray)
    for n in range(1, lay.supply_count + 1):
        held = f'<child_model>{models.brick_name(n)}</child_model>' in anchor
        assert held == (n not in lay.tray)
    f = _FakeTray(lay)
    assert not f.anchored & set(lay.tray)
    assert f.load_start_tray()
    f.poses[lay.tray[0]] = (0.5, 0.5, 0.0, 0.0, 1.0)     # one fell off
    assert not f.load_start_tray()
    assert any('STOPPED before building' in m for k, m in f.lines if k == 'error')


def test_a_brick_the_pallet_does_not_let_go_is_not_locked_to_the_tray():
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay)
    f.tray = {}
    stuck = f.depot[0]
    f.stuck = {stuck}
    todo = list(range(lay.count))[L.tray_capacity():]
    f.load_tray(todo, list(f.depot))
    assert ('tray_attach', stuck) not in f.sent
    assert stuck in f.depot
    assert sum(1 for n, *_ in f.teleported if n == stuck) == 3      # LOAD_TRIES
    assert any('could not be put on the tray' in m for k, m in f.lines if k == 'warn')


def test_a_move_gazebo_did_not_confirm_still_counts_if_the_brick_is_there():
    """The third Gazebo run of 13: under load the set_pose answer can be lost
    while the brick still moves. Where the brick lies decides."""
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay)
    f.tray = {}
    moved = f._teleport

    def late(n, x, y, z, yaw):
        moved(n, x, y, z, yaw)
        return False                               # no answer, but it went
    f._teleport = late
    todo = list(range(lay.count))[L.tray_capacity():]
    assert f.load_tray(todo, list(f.depot))
    assert len(f.tray) == L.tray_capacity()


def test_a_brick_left_loose_on_the_robot_stops_the_build():
    """A brick neither on its tray spot nor on its pallet (the third run left
    one lying on top of the tray) must not be driven around: stop and say."""
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay)
    f.tray = {}
    todo = list(range(lay.count))[L.tray_capacity():]
    order = [b for i in todo for b in f.depot if f._fits(b, lay.slots[i])]
    loose = order[0]
    moved = f._teleport

    def astray(n, x, y, z, yaw):
        if n != loose:
            return moved(n, x, y, z, yaw)
        f.poses[n] = (x, y, z + 0.3, yaw, 1.0)     # landed on top, not on its spot
        return True
    f._teleport = astray
    assert not f.load_tray(todo, list(f.depot))
    assert any(k == 'error' and f'STOPPED: brick {loose} lies loose' in m for k, m in f.lines)
    assert ('tray_attach', loose) not in f.sent


def test_the_tray_checks_work_away_from_the_origin():
    """The fourth Gazebo run of 13: at robot position 2 a brick lying on its
    spot was compared, seen from the base, with its spot in site
    coordinates, and the build stopped. Both checks must work anywhere."""
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay)
    f.base_xy = (-0.5, 3.0)
    for n, p in list(f.poses.items()):              # the robot started there
        f.poses[n] = (p[0] - 0.5, p[1] + 3.0) + p[2:]
    assert f.load_start_tray()
    f.tray = {}
    todo = list(range(lay.count))[L.tray_capacity():]
    assert f.load_tray(todo, list(f.depot))
    assert len(f.tray) == L.tray_capacity()
    assert not any(k == 'error' for k, _m in f.lines)


def test_an_empty_tray_asks_to_be_loaded_and_is_loaded():
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay)
    f.base_xy = (1.0, 2.0)
    f.tray = {}                                     # every brick on it was laid
    waiting = list(f.depot)
    todo = [i for i in range(lay.count)][L.tray_capacity():]
    assert not f.tray_has_brick_for(todo[0])
    assert f.load_tray(todo, waiting)
    assert any(k == 'warn' and m.startswith('LOAD THE TRAY:') for k, m in f.lines)
    assert len(f.tray) == L.tray_capacity()
    assert f.tray_has_brick_for(todo[0])
    # put on the tray where the robot stands, then locked to it
    cells = L.tray_cells()
    for n, x, y, z in f.teleported:
        k = f._tray_spot(n)
        assert (x, y) == pytest.approx((1.0 + cells[k][0], 2.0 + cells[k][1]))
        assert ('tray_attach', n) in f.sent
    assert len(f.depot) == len(waiting) - L.tray_capacity()


def test_without_auto_move_it_waits_for_loaded():
    lay = L.plan(shape='custom', points=USER_HOUSE, door=4, door_wall=6, supply_style='tray')
    f = _FakeTray(lay, auto=False)
    f.tray = {}
    f.flags['tray_loaded'] = True                  # R was pressed
    todo = list(range(lay.count))[L.tray_capacity():]
    # load_tray clears an old R first, so a press before the ask does not count
    calls = []

    def take(name):
        calls.append(name)
        if len(calls) == 1:
            f.flags[name] = False
            return False
        return True
    f._take_flag = take
    assert f.load_tray(todo, list(f.depot))
    assert len(calls) >= 2


# ------------------------------------------------- the floor plan upload

def test_the_house_picture_becomes_its_outline_door_and_guides():
    plan = floor_plan.read_floor_plan(HOUSE_PICTURE)
    assert len(plan.points) == 4                     # the outer walls: a rectangle
    w, d = plan.size
    assert max(w, d) == pytest.approx(floor_plan.DEFAULT_LONGEST, abs=0.15)
    assert d > w                                     # drawn taller than wide
    assert len(plan.doors) == 1                      # the entry, in the bottom wall
    wall, bricks, centre = plan.doors[0]
    a, b = plan.points[wall - 1], plan.points[wall % 4]
    assert a[1] == b[1] == min(p[1] for p in plan.points)
    assert 2 <= bricks <= 6
    assert centre > math.dist(a, b) / 2               # right of the middle, as drawn
    assert plan.windows >= 3                          # thin lines in the wall: built as wall
    assert len(plan.guides) >= 4                      # inside walls, shown only
    lay = L.plan(shape='custom', points=plan.points_text(), doors=plan.doors_text(),
                 supply_style='tray')
    assert lay.doors and lay.count > 50


def test_the_notch_picture_and_its_doorway():
    plan = floor_plan.read_floor_plan(NOTCH_PICTURE, 6.0)
    assert len(plan.points) == 8
    assert max(plan.size) == pytest.approx(6.0, abs=0.15)
    assert len(plan.doors) == 1 and plan.windows == 0 and not plan.guides
    L.plan(shape='custom', points=plan.points_text(), doors=plan.doors_text(),
           supply_style='tray')


def test_a_bad_picture_or_size_is_refused(tmp_path):
    with pytest.raises(floor_plan.FloorPlanError, match='picture'):
        floor_plan.read_floor_plan(str(tmp_path / 'plan.txt'))
    with pytest.raises(floor_plan.FloorPlanError, match='longest side'):
        floor_plan.read_floor_plan(HOUSE_PICTURE, 12.0)
    Image = pytest.importorskip('PIL.Image')
    blank = tmp_path / 'blank.png'
    Image.new('RGB', (200, 100), 'white').save(blank)
    with pytest.raises(floor_plan.FloorPlanError, match='blank'):
        floor_plan.read_floor_plan(str(blank))


# ------------------------------------------------- the window

def test_the_window_reads_the_tray_lines():
    ev = G.parse_line('[brick_place]: LOAD THE TRAY: the tray on the robot has no brick')
    assert ev == ('tray', 'the tray on the robot has no brick')
    ev = G.parse_line('[INFO] [brick_place]: tray loaded: 12 brick(s) on the robot')
    assert ev[0] == 'tray_done'


def _open():
    if not os.environ.get('DISPLAY'):
        pytest.skip('no display')
    tk = pytest.importorskip('tkinter')
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('no display')
    return tk, root


def _settle(app, root):
    for _ in range(300):
        root.update()
        if not app.planner.busy() and app._pending is None and not app.checking:
            break
        root.after(20)
    root.update()


def test_window_uploaded_plan_sets_the_corners_doors_and_tray():
    tk, root = _open()
    try:
        app = G.App(root)
        _settle(app, root)
        assert 'R tray loaded' in [b.cget('text') for b in app.jog_btns]
        plan = floor_plan.read_floor_plan(HOUSE_PICTURE)
        # what upload_plan does after the file and size dialogs
        app.upload = plan
        app.vars['shape'].set('custom')
        app.vars['door'].set('0')
        app._set_points(plan.points_text())
        app.vars['supply_style'].set(L.CUSTOM_SUPPLY_STYLE)
        _settle(app, root)
        assert app.values()['doors'] == plan.doors_text()
        assert 'Uploaded smallhouse01.jpg' in app.corner_msg.cget('text')
        assert app.lay is not None and app.lay.supply_style == 'tray'
        assert any(a.startswith('custom_doors:=') for a in app.command())
        # a moved corner: the doorways no longer apply
        pts = list(plan.points)
        pts[0] = (pts[0][0] - 0.47, pts[0][1])
        pts[3] = (pts[3][0] - 0.47, pts[3][1])
        app._set_points('; '.join(f'{x:g},{y:g}' for x, y in pts))
        assert app._upload_now() is None and app.values().get('doors') is None
        app.clear_corners()
        assert app.upload is None
    finally:
        root.destroy()
