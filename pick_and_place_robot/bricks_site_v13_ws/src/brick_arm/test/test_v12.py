"""Version 12: a tracked base (differential track drive) with the arm on it,
turning square before it builds; a chosen starting brick (Auto / Manual);
hand driving at a speed set in real time and changed while it drives."""

import math
import os
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest

from brick_arm import drive, kinematics, move_base, route, tracks
from brick_arm import layout as L
from brick_arm import wall_gui as G

HERE = os.path.dirname(__file__)
PKG = os.path.join(HERE, '..')


def _urdf():
    with open(os.path.join(PKG, 'urdf', 'brick_arm.urdf')) as f:
        return f.read()


# ------------------------------------------------- the robot model

def test_the_urdf_tracks_are_the_ones_tracks_py_writes():
    text = _urdf()
    begin = text.index('  <!-- BEGIN TRACKS')
    end = text.index('  <!-- END TRACKS -->\n') + len('  <!-- END TRACKS -->\n')
    assert text[begin:end] == tracks.urdf()
    assert 'wheel_' not in text                       # the four wheels are gone


def test_the_arm_and_its_pedestal_stand_on_the_chassis():
    """In 11 the chassis turned under the arm (the arm hung on base_link):
    now the arm turns and moves with the tracked chassis."""
    robot = ET.fromstring(_urdf())
    joints = {j.get('name'): j for j in robot.findall('joint')}
    links = {k.get('name'): k for k in robot.findall('link')}
    assert joints['base_yaw'].find('parent').get('link') == 'chassis'
    assert joints['chassis_yaw'].find('child').get('link') == 'chassis'
    assert not links['base_link'].findall('visual')          # nothing rides on the slides
    names = {v.get('name') for v in links['chassis'].findall('visual')}
    assert {'pedestal', 'deck', 'hull'} <= names
    # the shoulder is where the kinematics has it (the arm did not move)
    assert joints['base_yaw'].find('origin').get('xyz') == f'0 0 {kinematics.BASE_HEIGHT:g}'


def test_each_track_has_a_sprocket_two_road_wheels_and_an_idler():
    for k in (0, 1):
        kinds = [w.kind for w in tracks.WHEELS if w.side == k]
        assert kinds == ['sprocket', 'road', 'road', 'idler']
    s = next(w for w in tracks.WHEELS if w.kind == 'sprocket')
    i = next(w for w in tracks.WHEELS if w.kind == 'idler')
    assert s.x < 0 < i.x                                     # sprocket at the back
    for w in tracks.WHEELS:
        assert w.z - w.radius == pytest.approx(tracks.BELT)  # all ride on the belt
    # the whole base fits the round footprint the planner keeps clear
    from brick_arm import stations
    assert math.hypot(tracks.LENGTH / 2, tracks.WIDTH / 2) < stations.BASE_RADIUS


# ------------------------------------------------- differential drive

def test_track_speeds_and_body_motion_are_inverse():
    for v, w in ((0.4, 0.0), (0.0, 0.9), (0.3, -0.5), (-0.2, 0.4)):
        left, right = tracks.side_speeds(v, w)
        assert tracks.body_motion(left, right) == pytest.approx((v, w))
    assert tracks.body_motion(0.3, 0.3) == pytest.approx((0.3, 0.0))     # straight
    v, w = tracks.body_motion(-0.2, 0.2)                                  # on the spot
    assert v == pytest.approx(0) and w > 0


def test_holding_two_keys_drives_a_curve():
    sp = route.PRESETS['fast']
    assert drive.combine(['forward', 'left']) == 'forward_left'
    assert drive.combine(['back', 'right']) == 'back_right'
    assert drive.combine(['left']) == 'left' and drive.combine([]) is None
    s = drive.step(drive.BaseState(), 'forward_left', 1.0, sp)
    assert s.x > 0 and s.y > 0 and s.heading > 0                         # curving left
    left, right = drive.belt_speeds('forward_left', sp)
    assert right == pytest.approx(sp.base) and 0 < left < right          # inner belt slower
    s = drive.step(drive.BaseState(), 'back_left', 1.0, sp)
    assert s.x < 0 and s.heading > 0                                     # nose swings left
    # the arc is exact: heading and position agree with a circle
    v, w = drive.rates('forward_right', sp)
    s = drive.step(drive.BaseState(), 'forward_right', 2.0, sp)
    r = v / w
    assert math.hypot(s.x, s.y - r) == pytest.approx(abs(r))


def test_turning_on_the_spot_never_beats_the_turn_rate():
    sp = route.Speed(base_mm_s=route.MAX_BASE_MM_S)
    for word in drive.MOTION:
        assert abs(drive.rates(word, sp)[1]) <= drive.TURN_RATE + 1e-9


# ------------------------------------------------- square before building

def test_the_drive_ends_square_to_the_site():
    phases, h = route.drive_plan([(1.0, 1.0)], (0.0, 0.0), 0.0, end_heading=0.0)
    assert phases[-1][0] == 'turn' and h == pytest.approx(0.0)
    samples, h = route.drive_samples([(1.0, 1.0), (-0.5, 1.0)], (0.0, 0.0), 0.3,
                                     end_heading=0.0)
    assert h == pytest.approx(0.0) and samples[-1][1][2] == pytest.approx(0.0)
    assert samples[-1][1][:2] == pytest.approx([-0.5, 1.0])
    # it turns the short way: from 350 deg it turns +10, not -350
    assert route.square_turn(math.radians(350)) == pytest.approx(math.radians(10))
    # only a turn on the spot, and it moves nothing
    samples, _ = route.drive_samples([], (0.5, 0.5), 1.0, end_heading=0.0)
    assert all(s[1][:2] == [0.5, 0.5] for s in samples)
    assert route.drive_samples([], (0.5, 0.5), 0.0, end_heading=0.0)[0] == []


# ------------------------------------------------- real time and live speed

def test_the_real_time_factor_is_measured():
    rt = drive.RealTime()
    assert rt.factor() == 1.0                              # nothing seen yet
    for k in range(30):
        rt.feed(sim_s=10 + k * 0.05, wall_s=100 + k * 0.1)  # Gazebo at half speed
    assert rt.factor() == pytest.approx(0.5)
    rt.feed(sim_s=0.0, wall_s=103.1)                       # restarted: forget the old
    assert rt.factor() == 1.0


def test_the_drive_speed_is_kept_in_real_time():
    sp = route.PRESETS['fast']
    sim, real = drive.drive_speed(sp, 300, 0.5)            # Gazebo at half real time
    assert sim.base_mm_s == pytest.approx(550) and real == pytest.approx(275)   # slides' limit
    sim, real = drive.drive_speed(sp, 200, 0.5)
    assert sim.base_mm_s == pytest.approx(400) and real == pytest.approx(200)
    sim, real = drive.drive_speed(sp, 400, 2.0)            # Gazebo faster than real time
    assert sim.base_mm_s == pytest.approx(200) and real == pytest.approx(400)
    assert sim.joint_rpm == sp.joint_rpm                   # only the base changes


def test_speed_words_change_the_driving_speed():
    assert drive.parse('speed 350') == ('speed', 350.0)
    assert drive.parse('speed 5000') == ('speed', drive.MAX_DRIVE_MM_S)
    assert drive.parse('faster') == ('faster', None)
    assert drive.parse('forward_left') == ('forward_left', None)
    assert drive.parse('fly') == (None, None) and drive.parse('speed x') == (None, None)
    assert drive.next_speed(400, 'faster') == 450 and drive.next_speed(400, 'slower') == 350
    assert drive.next_speed(drive.MIN_DRIVE_MM_S, 'slower') == drive.MIN_DRIVE_MM_S
    assert move_base.parse_serve_line('drive speed 300', None) == (('drive', 'speed 300'), None)
    assert move_base.parse_serve_line('drive forward_right', None) == \
        (('drive', 'forward_right'), None)


def test_the_window_reads_the_real_time_driving_lines():
    ev = G.parse_line('[brick_place]: driving forward and left from (0.10, 0.20), facing 30 deg '
                      'at 275 mm/s real time; Gazebo runs at 0.50 x real time, so the base can '
                      'do 275 mm/s of real time at most (hold the key; ...)')
    assert ev == ('driving', 'forward and left', 0.1, 0.2, 30.0, 275.0, 0.5)
    ev = G.parse_line('[brick_place]: driving back from (0.00, 0.00), facing 0 deg at 400 mm/s '
                      'real time (hold the key)')
    assert ev[0] == 'driving' and ev[-1] is None
    assert G.parse_line('[brick_place]: driving speed set to 450 mm/s (real time)') == \
        ('speed', 450.0)


# ------------------------------------------------- the starting brick

def _straight(columns=6, rows=2):
    return L.plan(shape='straight', columns=columns, rows=rows, x=0.9, y=0.0, yaw_deg=90.0)


def test_auto_start_keeps_the_plans_order():
    lay = _straight()
    assert L.start_order(lay, None) == list(range(lay.count))
    assert L.start_order(lay, 999) == list(range(lay.count))


def test_an_open_wall_starts_at_the_chosen_brick_then_goes_back_the_other_way():
    lay = _straight()
    bottom = [i for i, s in enumerate(lay.slots) if s.course == 0]
    start = bottom[2]
    order = L.start_order(lay, start)
    assert sorted(order) == list(range(lay.count))
    assert order[0] == start
    first = order[:len(bottom)]
    assert first == bottom[2:] + bottom[:2][::-1]          # out to the end, then back
    assert all(lay.slots[i].course == 0 for i in first)    # course by course
    top = order[len(bottom):]
    near = min(top, key=lambda i: math.dist((lay.slots[i].x, lay.slots[i].y),
                                            (lay.slots[start].x, lay.slots[start].y)))
    assert top[0] == near                                  # course 2 starts over it


def _hops(lay, order):
    """Distances between pieces laid one after the other."""
    return [math.dist((lay.slots[a].x, lay.slots[a].y), (lay.slots[b].x, lay.slots[b].y))
            for a, b in zip(order, order[1:])]


def test_a_closed_room_goes_round_from_the_chosen_brick():
    lay = L.plan(shape='custom', points='-0.5,0.9; 1.0,0.9; 1.0,2.1; -0.5,2.1',
                 closed=True, rows=2, door=0)                 # no doorway: a ring
    bottom = [i for i, s in enumerate(lay.slots) if s.course == 0]
    assert L.course_is_ring([lay.slots[i] for i in bottom])
    start = bottom[7]
    order = L.start_order(lay, start)
    first = order[:len(bottom)]
    assert first[0] == start and sorted(first) == bottom
    assert max(_hops(lay, first)) < L.NEXT_PIECE            # round the ring, piece by piece


def test_a_room_with_a_doorway_walks_each_side_and_jumps_the_door_once():
    lay = L.plan(shape='custom', points='-0.45,0.9; 0.9,0.9; 0.9,2.025; -0.45,2.025',
                 closed=True, rows=1)
    bottom = [i for i, s in enumerate(lay.slots) if s.course == 0]
    assert not L.course_is_ring([lay.slots[i] for i in bottom])     # this one has a gap
    order = L.start_order(lay, bottom[7])
    assert order[0] == bottom[7] and sorted(order) == sorted(bottom)
    assert sum(h > L.NEXT_PIECE for h in _hops(lay, order)) <= 1


def test_clicking_any_course_picks_the_bottom_brick_under_it():
    lay = _straight()
    up = next(i for i, s in enumerate(lay.slots) if s.course == 1)
    got = L.start_slot_at(lay, lay.slots[up].x, lay.slots[up].y)
    assert lay.slots[got].course == 0
    assert math.dist((lay.slots[got].x, lay.slots[got].y),
                     (lay.slots[up].x, lay.slots[up].y)) < L.BRICK_LENGTH
    assert G.start_slot_for(lay, None) is None and G.start_slot_for(None, (0, 0)) is None


def test_the_launch_line_carries_the_starting_brick():
    lay = _straight()
    cmd = G.command(lay, route.PRESETS['fast'], start_slot=3)
    assert 'start_slot:=4' in cmd                          # numbered from 1, as shown
    assert not any(a.startswith('start_slot') for a in G.command(lay, route.PRESETS['fast']))
    with open(os.path.join(PKG, 'launch', 'sim.launch.py')) as f:
        launch = f.read()
    assert "'start_slot'" in launch


# ------------------------------------------------- the window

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


def _key(root, widget, sym, kind='KeyPress'):
    widget.focus_force()
    root.update()
    widget.event_generate(f'<{kind}>', keysym=sym)
    root.update()


def test_window_manual_start_click_picks_the_brick_and_launches_with_it():
    tk, root = _open()
    try:
        app = G.App(root)
        _settle(app, root)
        assert app.start_slot() is None and 'robot chooses' in app.start_text.cget('text')
        app.start_mode.set('manual')
        app._start_mode_changed()
        assert 'click a brick' in app.start_text.cget('text')
        i = next(k for k, s in enumerate(app.lay.slots) if s.course == 0 and k > 2)
        s = app.lay.slots[i]
        app.map.draw(app.lay)
        u, v = app.map.px(s.x, s.y)
        app.map.c.event_generate('<ButtonPress-1>', x=int(u), y=int(v))
        app.map.c.event_generate('<ButtonRelease-1>', x=int(u), y=int(v))
        root.update()
        assert app.start_slot() == i
        assert f'slot {i + 1}' in app.start_text.cget('text')
        assert f'start_slot:={i + 1}' in app.command()
        app.start_mode.set('auto')
        app._start_mode_changed()
        assert not any(a.startswith('start_slot') for a in app.command())
    finally:
        root.destroy()


def test_window_sends_curves_and_speed_changes_while_driving():
    tk, root = _open()
    sleeper = subprocess.Popen(['sleep', '60'])
    mover = subprocess.Popen(['cat'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                             bufsize=1)
    try:
        app = G.App(root)
        _settle(app, root)
        app.proc, app.mover = sleeper, mover
        app._show_alert()
        _key(root, app.map.c, 'w')
        assert mover.stdout.readline().strip() == f'drive speed {app.drive_speed.get()}'
        assert mover.stdout.readline().strip() == 'drive forward'
        _key(root, app.map.c, 'a')                         # W + A: a curve to the left
        line = mover.stdout.readline().strip()
        while line == 'drive forward':
            line = mover.stdout.readline().strip()
        assert line == 'drive forward_left'
        before = app.drive_speed.get()
        _key(root, app.map.c, 'plus')                      # faster, at once
        line = mover.stdout.readline().strip()
        while line.startswith('drive forward'):
            line = mover.stdout.readline().strip()
        assert line == f'drive speed {before + int(drive.SPEED_STEP)}'
        assert '(real time)' in app.drive_speed_text.cget('text')
        for k in ('w', 'a'):
            _key(root, app.map.c, k, 'KeyRelease')
        end = time.monotonic() + 2
        while app.held and time.monotonic() < end:
            root.update()
        assert not app.held
        app._event(('speed', 600.0))                       # the robot says so: the slider follows
        assert app.drive_speed.get() == 600
        app.proc = app.mover = None
    finally:
        sleeper.kill()
        mover.kill()
        root.destroy()


def test_window_draws_tracks():
    tk, root = _open()
    try:
        app = G.App(root)
        _settle(app, root)
        app.map.draw(app.lay)
        app.map.c.update()
        assert app.map.c.find_all()
        app.heading = math.radians(40)
        app.redraw()
        root.update()
    finally:
        root.destroy()


class _FakeArm:
    """Just enough of BrickPlacer for arm_is_free: a wrist that moves only
    when `free` is true; `unstick_on_release` frees it once every lock is
    released."""
    def __init__(self, free, unstick_on_release=False):
        self.free, self.unstick = free, unstick_on_release
        self.wrist = 0.0
        self.q = None
        self.sent = {'detach': 0, 'free': 0, 'hold': 0}
        self.anchored = {1, 2}
        mk = (lambda kind: type('P', (), {'publish': lambda _s, _m: self._pub(kind)})())
        self.detach_pubs = {n: mk('detach') for n in (1, 2)}
        self.free_pubs = {n: mk('free') for n in (1, 2)}
        self.hold_pubs = {n: mk('hold') for n in (1, 2)}
        self.lines = []
        self.arm = None

    def _pub(self, kind):
        self.sent[kind] += 1
        if kind == 'detach' and self.unstick:
            self.free = True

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

    def current_arm_position(self):
        return [0.0, 0.034, 2.06, 1.048, self.wrist]

    def _joint_traj(self, q0, q1):
        return q1

    def _send(self, client, goal):
        if self.free:
            self.wrist = goal[4]

    def _sleep(self, seconds):
        pass


def test_the_start_up_check_passes_when_the_arm_moves():
    from brick_arm.brick_place import BrickPlacer
    f = _FakeArm(free=True)
    f._wrist_test = BrickPlacer._wrist_test.__get__(f)
    assert BrickPlacer.arm_is_free(f)
    assert f.sent['detach'] == 0 and f.wrist == 0.0      # turned back
    assert not any(k == 'error' for k, _ in f.lines)


def test_the_start_up_check_releases_a_left_over_lock():
    from brick_arm.brick_place import BrickPlacer
    f = _FakeArm(free=False, unstick_on_release=True)
    f._wrist_test = BrickPlacer._wrist_test.__get__(f)
    assert BrickPlacer.arm_is_free(f)
    assert f.sent == {'detach': 2, 'free': 2, 'hold': 2}  # waiting bricks held again
    assert any('moves freely now' in m for _, m in f.lines)


def test_the_start_up_check_stops_when_the_arm_stays_stuck():
    from brick_arm.brick_place import BrickPlacer
    f = _FakeArm(free=False)
    f._wrist_test = BrickPlacer._wrist_test.__get__(f)
    assert not BrickPlacer.arm_is_free(f)
    errors = [m for k, m in f.lines if k == 'error']
    assert errors and 'Close Gazebo and launch again' in errors[0]


def test_the_start_up_check_fails_if_the_arm_sticks_on_the_way_back():
    from brick_arm.brick_place import BrickPlacer
    f = _FakeArm(free=True)
    sends = []

    def send(client, goal):
        sends.append(goal[4])
        if len(sends) == 1:         # out: moves; then the arm is stuck
            f.wrist = goal[4]
    f._send = send
    f._wrist_test = BrickPlacer._wrist_test.__get__(f)
    assert not f._wrist_test()
