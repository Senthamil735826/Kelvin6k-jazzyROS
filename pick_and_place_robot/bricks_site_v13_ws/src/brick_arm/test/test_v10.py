"""Version 10: brick types, real speeds, the custom shape (a house) with
interlocked corners, the mobile base and its robot positions, and the
window's side view. Runs without ROS: python3 -m pytest test/"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from brick_arm import layout as L  # noqa: E402
from brick_arm import models  # noqa: E402
from brick_arm import route  # noqa: E402
from brick_arm import stations as st  # noqa: E402
from brick_arm import wall_gui as G  # noqa: E402
from brick_arm import wall_input  # noqa: E402

BRICK = 'uk'          # conftest.py: every test here plans with the UK brick
HOUSE = '-1.2,0.6; 1.8,0.6; 1.8,2.6; -1.2,2.6'
L_SHAPE = '0,0.8; 2,0.8; 2,2.1; 1,2.1; 1,2.8; 0,2.8'


# ---- brick types --------------------------------------------------------------

def test_brick_types_are_real_sizes_with_mass_from_density():
    uk = L.brick_type('uk')
    assert (uk.length, uk.width, uk.height, uk.joint) == (0.215, 0.1025, 0.065, 0.010)
    assert uk.mass == 2.65                              # the maker's figure
    assert L.brick_type('us').mass == pytest.approx(1.939)
    assert L.brick_type('india').height == 0.090
    assert L.brick_type('de_nf').length == 0.240
    for key in ('uk', 'us', 'india', 'de_nf', 'au'):
        assert L.brick_type(key).interlocks, key       # 2 (W + j) = L + j
    assert not L.brick_type('v9').interlocks
    own = L.brick_type('custom:230x110x70:10')
    assert (own.length, own.width, own.height, own.joint) == (0.23, 0.11, 0.07, 0.01)
    with pytest.raises(L.LayoutError):
        L.brick_type('custom:500x110x70')               # longer than the gripper takes
    with pytest.raises(L.LayoutError):
        L.brick_type('brick of gold')


def test_set_brick_changes_everything_that_depends_on_the_brick():
    L.set_brick('de_nf')
    lay = L.plan()
    assert lay.brick == 'de_nf'
    assert all(abs(s.z - L.resting_height(s.course)) < 1e-9 for s in lay.slots)
    assert L.resting_height(1) == pytest.approx(0.071 * 1.5)
    assert L.FINGER_OPEN == pytest.approx(0.115 / 2 + 0.02)
    assert L.plan(brick='uk').brick == 'uk' and L.BRICK_LENGTH == 0.215


@pytest.mark.parametrize('key', list(L.BRICK_TYPES))
def test_every_shape_plans_with_every_brick(key):
    for shape in L.SHAPES:
        if key == 'india' and shape == 'arch':
            continue                    # 90 mm high: the default arch would tip; see below
        lay = L.plan(shape=shape, brick=key)
        assert lay.count > 0 and lay.brick == key


def test_a_tall_brick_arch_is_refused_with_the_reason():
    with pytest.raises(L.LayoutError, match='tip over'):
        L.plan(shape='arch', brick='india')


def test_brick_physics_in_gazebo_follow_the_brick():
    L.set_brick('india')
    sdf = models.brick_model('brick_1', 0.5, 0.5, 0.045)
    mass = float(ET.fromstring(f'<sdf>{sdf}</sdf>').find('.//mass').text)
    assert mass == pytest.approx(L.BRICK_MASS, rel=1e-5)
    assert f'<mu>{L.BRICK_FRICTION}' in sdf and 'restitution_coefficient' in sdf


# ---- corners interlock, half bricks only where they belong -------------------

@pytest.mark.parametrize('shape', ['rectangle', 'room', 'box'])
def test_corners_interlock_with_whole_bricks(shape):
    lay = L.plan(shape=shape)
    assert lay.cut_count == 0
    places = L.half_brick_places(lay)
    assert places['run'] == 0 and places['end'] == 0     # halves only at door jambs
    assert places['jamb'] == lay.half_count
    assert min(o for o, _ in L.joint_offsets(lay.slots)) >= L.BRICK_LENGTH / 2 - 0.005


def test_bond_report_says_where_the_half_bricks_go():
    text = '\n'.join(L.brick_report(L.plan(shape='room')))
    assert 'interlock' in text and 'beside the doorway' in text
    text = '\n'.join(L.brick_report(L.plan()))
    assert 'at the ends of the walls' in text


# ---- the custom shape ----------------------------------------------------------

def test_custom_points_are_snapped_square_and_checked():
    pts = L.custom_geometry('0,1; 2.01,1; 2.01,2.5; 0,2.5')
    g = L.custom_grid()
    assert len(pts) == 4 and pts[1][1] == pts[0][1] and pts[2][0] == pts[1][0]
    for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):      # whole half-modules long
        n = (abs(bx - ax) + abs(by - ay)) / g
        assert abs(n - round(n)) < 1e-6
    with pytest.raises(L.LayoutError, match='along x or y'):
        L.custom_geometry('0,1; 2,2; 0,3; -1,2')
    with pytest.raises(L.LayoutError, match='at least'):
        L.custom_geometry('0,1; 2,1', closed=True)
    with pytest.raises(L.LayoutError, match='shorter than one brick'):
        L.custom_geometry('0,1; 0.1,1; 0.1,2', closed=False)
    assert L.parse_points('1,2; 3,4') == [(1.0, 2.0), (3.0, 4.0)]
    with pytest.raises(L.LayoutError):
        L.parse_points('1,2; x')


@pytest.mark.parametrize('pts,closed,door', [(HOUSE, True, 2), (L_SHAPE, True, 0),
                                             (L_SHAPE, True, 1), ('', True, 2),
                                             ('0,1; 1.5,1; 1.5,2', False, 1),
                                             ('0,1; 0,0.6; 1.5,0.6; 1.5,1.6', False, 0)])
def test_custom_walls_interlock_and_keep_a_half_brick_lap(pts, closed, door):
    slots = L.custom_slots(pts, closed, 4, door=door)
    assert L.support_problem(slots) is None and L.finger_clash(slots) is None
    assert all(L.piece_kind(s.length) != 'cut' for s in slots)
    laps = [o for o, _ in L.joint_offsets(slots)]
    assert min(laps) >= L.BRICK_LENGTH / 2 - 0.005       # every joint half a brick off
    for i, a in enumerate(slots):                         # nothing overlaps
        ca = L.rect_corners(a.x, a.y, a.yaw, a.length, L.BRICK_WIDTH, -0.003)
        for b in slots[i + 1:]:
            if b.course == a.course:
                assert not L.rects_overlap(ca, L.rect_corners(b.x, b.y, b.yaw, b.length,
                                                              L.BRICK_WIDTH, -0.003))


def test_a_tall_house_from_heaps_gets_a_heap_at_every_position():
    lay = L.plan(shape='custom', points=HOUSE, door=2, rows=5, supply_style='pile')
    assert len(lay.stations) > 1 and len(lay.pile_heaps) >= len(lay.stations)


def test_a_closed_house_needs_half_bricks_only_at_the_door():
    lay = L.plan(shape='custom', points=HOUSE, door=2, rows=4)
    assert len(lay.stations) > 1        # (version 11 plans it from 3 positions, 10.x from 4)
    places = L.half_brick_places(lay)
    assert places['jamb'] == lay.half_count > 0 and places['end'] == places['run'] == 0
    lay = L.plan(shape='custom', points=HOUSE, door=0, rows=4)
    assert lay.half_count == 0 and lay.cut_count == 0


def test_the_doorway_leaves_whole_bricks_beside_it():
    with pytest.raises(L.LayoutError, match='doorway'):
        L.custom_slots('0,1; 1.0,1; 1.0,2; 0,2', True, 2, door=4)


# ---- the robot's positions ------------------------------------------------------

def test_a_house_is_built_from_more_than_one_position():
    # Pallets beside every position (version 13: custom shapes default to
    # the tray on the robot; see test_v13).
    lay = L.plan(shape='custom', points=HOUSE, door=2, supply_style='pallet')
    assert len(lay.stations) > 1
    # Version 13: the robot carries the brick tray and is bigger (round it,
    # stations.BASE_RADIUS 0.57 m): at (0, 0) it would stand on the front
    # wall at y = 0.6, so its first position is a clear one.
    front = 0.6 - L.BRICK_WIDTH / 2
    first = lay.stations[0]
    assert first == (0.0, 0.0) or front < st.BASE_RADIUS + st.STRUCTURE_CLEAR
    assert len(lay.slot_station) == lay.count
    for i, s in enumerate(lay.slots):              # every piece reachable from its position
        assert st.reaches(lay.stations[lay.station_of_slot(i)], s, lay.travel_z)
    # every supply brick waits within reach of the position that uses it
    for n in range(1, lay.supply_count + 1):
        bx, by = lay.stations[lay.station_of_supply(n)]
        x, y, z, yaw = lay.supply_pose(n)
        assert L._reachable(x - bx, y - by, z, yaw)
    # no supply inside the house (version 11: unless the robot builds from
    # inside it); the base never drives through a wall already laid
    for n, (x, y) in enumerate(lay.supply, start=1):
        bx, by = lay.stations[lay.station_of_supply(n)]
        assert not L.inside_polygon(x, y, lay.points) or L.inside_polygon(bx, by, lay.points)
    here, laid = (0.0, 0.0), set()
    for k, (p, path) in enumerate(zip(lay.stations, lay.station_paths)):
        clear = st.Clearance([st.slot_rect(lay.slots[i]) for i in laid],
                             st.BASE_RADIUS + st.DRIVE_CLEAR)
        for q in path:
            assert st.path_clear(here, q, clear)
            here = q
        here = p
        laid |= {i for i in range(lay.count) if lay.station_of_slot(i) == k}


def test_bricks_are_numbered_by_slot_with_the_spares_last():
    lay = L.plan(shape='custom', points=HOUSE, door=2, spares=3)
    for i, s in enumerate(lay.slots):
        assert lay.piece_length(i + 1) == pytest.approx(s.length)
        assert lay.station_of_supply(i + 1) == lay.station_of_slot(i)
    assert sorted(n for p in lay.pallets for n in p.bricks) == list(
        range(1, lay.supply_count + 1))


def test_build_order_lays_what_a_brick_rests_on_first():
    lay = L.plan(shape='custom', points=HOUSE, door=2)
    need = st.prerequisites(lay.slots)
    for i in range(lay.count):
        assert all(k < i for k in need[i])


def test_a_structure_in_reach_needs_no_move():
    lay = L.plan()
    assert lay.stations == ((0.0, 0.0),) and L.station_report(lay) == []
    lay = L.plan(shape='custom', points='0.4,0.9; 0.4,1.4', closed=False, rows=1, door=0)
    assert len(lay.stations) == 1


def test_shifted_layout_is_the_same_plan_seen_from_the_base():
    lay = L.plan(shape='custom', points=HOUSE, door=2)
    moved = lay.shifted(1.0, 2.0)
    assert moved.slots[5].x == pytest.approx(lay.slots[5].x - 1.0)
    assert moved.supply_pose(3)[:2] == pytest.approx((lay.supply[2][0] - 1.0,
                                                      lay.supply[2][1] - 2.0))
    assert moved.pallets[0].x == pytest.approx(lay.pallets[0].x - 1.0)
    assert lay.shifted(0, 0) is lay


def test_station_report_and_estimate_include_the_moves():
    lay = L.plan(shape='custom', points='0.4,1.0; 3.0,1.0', closed=False, rows=1, door=0,
                 spares=0)
    assert len(lay.stations) == 2
    text = '\n'.join(L.station_report(lay))
    assert 'where it starts' in text and 'move right' in text and 'MOVE THE ROBOT' in text
    drive = route.base_time(lay.station_paths[1], (0.0, 0.0))
    straight = math.dist((0, 0), lay.stations[1]) / 0.2 * route.PROFILE_PEAK
    # v10.2: the chassis turns on the spot at every corner of the way
    assert drive >= straight - 1e-9
    assert route.estimate(lay) > drive + route.BASE_SETTLE


def test_custom_plan_round_trips_through_the_launch_arguments():
    lay = L.plan(shape='custom', points=HOUSE, door=2, door_wall=1, rows=2)
    args = dict(a.split(':=', 1) for a in wall_input.launch_arguments(lay, {}))
    assert args['wall_shape'] == 'custom' and 'wall_brick' not in args   # v10.2: one brick
    again = L.plan(shape='custom', points=args['custom_points'],
                   closed=L.bool_value(args['custom_closed']), rows=int(args['wall_rows']),
                   door=int(args['wall_door']), door_wall=int(args['door_wall']),
                   spares=int(args['spare_bricks']))
    assert again == lay


def test_gazebo_world_marks_the_robot_positions():
    lay = L.plan(shape='custom', points=HOUSE, door=2)
    path = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'site.sdf')
    with open(path) as f:
        world = ET.fromstring(models.world_sdf(f.read(), lay)).find('world')
    names = [m.get('name') for m in world.findall('model')]
    for k in range(2, len(lay.stations) + 1):
        assert f'robot_position_{k}' in names and f'robot_position_{k}_reach' in names


def test_robot_and_supply_stay_inside_the_safety_barrier():
    for pts, style in ((HOUSE, 'pallet'), ('', 'pile'), (L_SHAPE, 'pallet')):
        lay = L.plan(shape='custom', points=pts, door=1, supply_style=style)
        assert all(max(abs(x), abs(y)) <= st.BASE_LIMIT for x, y in lay.stations)
        for p in lay.pallets:
            assert all(max(abs(x), abs(y)) <= L.WORK_CELL_SUPPLY + 1e-6 for x, y in p.corners(0))
        for x, y in lay.supply:
            assert max(abs(x), abs(y)) < L.WORK_CELL_SUPPLY
    with pytest.raises(L.ReachError, match='safety barrier'):
        L.plan(shape='custom', points='-1.2,2.4; 1.8,2.4; 1.8,4.2; -1.2,4.2')
    path = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'site.sdf')
    world = ET.parse(path).getroot().find('world')
    for m in world.findall('model'):              # nothing else stands in the work cell
        if m.get('name') in ('ground_plane', 'work_slab', 'safety_barrier') or \
                m.get('name').startswith('brick'):
            continue
        px, py, _, _, _, yaw = [float(v) for v in m.findtext('pose').split()]
        c, s = math.cos(yaw), math.sin(yaw)
        for v in m.iter('visual'):
            vx, vy = [float(t) for t in (v.findtext('pose') or '0 0').split()[:2]]
            x, y = px + c * vx - s * vy, py + s * vx + c * vy
            assert max(abs(x), abs(y)) > st.WORK_CELL + 0.2, m.get('name')


def test_robot_has_a_tracked_base_on_two_slides():
    path = os.path.join(os.path.dirname(__file__), '..', 'urdf', 'brick_arm.urdf')
    robot = ET.parse(path).getroot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    for name in ('base_x', 'base_y'):
        assert joints[name].get('type') == 'prismatic'
        limit = joints[name].find('limit')
        assert float(limit.get('upper')) >= st.BASE_LIMIT
        assert float(limit.get('velocity')) >= route.MAX_BASE_MM_S / 1000
    wheels = [n for n, j in joints.items() if n.startswith('track_')
              and j.get('type') == 'continuous']
    assert len(wheels) == 8             # v12: sprocket, two road wheels, idler per track
    with open(os.path.join(os.path.dirname(__file__), '..', 'config',
                           'controllers.yaml')) as f:
        assert 'base_controller' in f.read()


# ---- the window ---------------------------------------------------------------

def test_window_adds_square_corners_on_the_brick_grid():
    text = G.add_corner('', 0.51, 1.02)
    assert text == '0.5,1'
    text = G.add_corner(text, 2.0, 1.1)               # nearer along x: same y
    pts = L.parse_points(text)
    n = (pts[1][0] - 0.5) / L.custom_grid()
    assert pts[1][1] == 1.0 and abs(n - round(n)) < 1e-6
    text = G.add_corner(text, 2.1, 2.3)               # nearer along y: same x
    pts = L.parse_points(text)
    assert pts[2][0] == pts[1][0]
    assert len(L.parse_points(G.drop_corner(text))) == 2


def test_window_reads_the_move_request_and_the_base_position():
    ev = G.parse_line('[brick_place]: MOVE THE ROBOT: everything it can reach from (0.00, '
                      '0.00) is built; 5 piece(s) left. Move it to the right (+x) to '
                      'position 2 of 2 at (1.00, 0.00); it carries on by itself.')
    assert ev[0] == 'move' and ev[2] == (1.0, 0.0) and ev[3] == 2
    assert G.parse_line('[brick_place]: base at (1.250, 0.250)') == ('base', 1.25, 0.25, 0.0)
    assert G.parse_line('[brick_place]: base at (1.250, 0.250), heading 90 deg')[3] == 90.0
    assert G.parse_line('[brick_place]: move refused: no clear way')[0] == 'refused'


def test_window_command_names_only_slower_speeds_and_auto_move():
    lay = L.plan(shape='custom', points=HOUSE, door=2)
    cmd = G.command(lay, route.DEFAULT, gui=False, auto_move=True)
    assert 'auto_move:=true' in cmd and not any('speed' in a for a in cmd)
    cmd = G.command(lay, route.Speed(1.0, 150, 100))
    for arg in ('joint_speed_rpm:=1', 'linear_speed:=150', 'base_speed:=100'):
        assert arg in cmd


def test_window_values_plan_a_custom_house_with_the_standard_brick():
    vals = G.defaults()
    vals.update(shape='custom', plan=L.PLAN_EXAMPLES['Two doors'])
    assert 'brick' not in vals                 # version 10.2: no brick choice
    vals = G.convert({k: str(v) for k, v in vals.items()})
    assert vals['brick'] == L.DEFAULT_BRICK and vals['closed'] is True
    lay = G.plan_values(vals)
    assert lay.shape == 'custom' and L.BRICK.length == 0.215
    assert any('Robot positions' in line for line in G.summary(lay))


def test_side_view_dome_and_arm_drawing_helpers():
    outer, inner = G.dome_outline()
    assert outer and all(far > near for (far, _), (near, _) in zip(outer, inner))
    assert max(z for _, z in outer) > 1.5                 # the arm reaches high
    pts = G.arm_points((0.0, 0.0, 0.0, 0.0, 0.0))         # straight up
    assert pts[-1][1] == pytest.approx(0.70 + 1.0 + 1.0 + 0.25)


def test_move_base_goal_from_the_request_or_a_jog():
    mb = pytest.importorskip('brick_arm.move_base')
    req = {'station': 2, 'x': 1.0, 'y': 0.25}
    assert mb.goal_from(req, None, use_next=True) == ((1.0, 0.25), None)
    assert mb.goal_from(None, None, use_next=True)[0] is None
    assert mb.goal_from(None, {'x': 1.0, 'y': 0.0}, dx=0.25) == ((1.25, 0.0), None)
    assert mb.goal_from(None, None, x=2.0, y=1.0) == ((2.0, 1.0), None)


def test_base_drive_is_smooth_and_at_the_base_speed():
    bp = pytest.importorskip('brick_arm.brick_place')
    samples = bp.base_path_samples([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], route.DEFAULT)
    assert samples[0][1] == [0.0, 0.0] and samples[-1][1] == pytest.approx([1.0, 1.0])
    top = max(math.hypot(*v) for _, _, v in samples)
    assert top <= route.MAX_BASE_MM_S / 1000 * route.PROFILE_PEAK + 1e-9
    assert samples[-1][2] == pytest.approx([0.0, 0.0], abs=1e-9)
