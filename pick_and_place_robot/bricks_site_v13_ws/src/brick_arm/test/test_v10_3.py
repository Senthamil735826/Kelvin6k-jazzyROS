"""Version 10.3: one panel with a fixed explanation box, robot controls on the
keyboard (W A S D / arrows / N) and on buttons that answer at once, a custom
building drawn by clicking its corners (with "connect last corner to first"
and an optional doorway), and no upload."""

import importlib.util
import os
import subprocess
import time

import pytest

from brick_arm import layout as L
from brick_arm import move_base
from brick_arm import route
from brick_arm import wall_gui as G
from brick_arm import wall_input
from brick_arm.wall_input import Ask

HERE = os.path.dirname(__file__)
PKG = os.path.join(HERE, '..')
STEP = L.custom_grid()


def _vals(**kw):
    vals = {k: str(v) for k, v in G.defaults().items()}
    vals.update({k: str(v) for k, v in kw.items()})
    return G.convert(vals)


# ------------------------------------------------ custom building by corners

def test_custom_building_comes_from_the_clicked_corners():
    vals = _vals(shape='custom')
    assert vals['points'] == L.default_custom_points()
    assert vals['closed'] is True and vals['plan_text'] == ''
    lay = G.plan_values(vals)
    assert len(lay.points) == 4 and lay.closed and lay.door == L.DEFAULT_DOOR


def test_connect_last_to_first_closes_the_outline_without_a_door():
    pts = '0,1; 1.35,1; 1.35,2.35; 0,2.35'
    shut = G.plan_values(_vals(shape='custom', points=pts, closed='true', door=0))
    open_ = G.plan_values(_vals(shape='custom', points=pts, closed='false', door=0))
    assert shut.closed and not open_.closed
    assert shut.count > open_.count            # the 4th wall, last corner -> first
    assert not shut.doors or all(d[1] == 0 for d in shut.doors)
    with_door = G.plan_values(_vals(shape='custom', points=pts, closed='true', door=2,
                                    door_wall=1))
    assert with_door.count < shut.count       # the doorway leaves a gap


def test_corner_line_says_what_is_missing():
    assert 'click 4 more' in G.corner_status({'points': '', 'closed': True})
    with pytest.raises(ValueError, match='No corners yet'):
        _vals(shape='custom', points='')      # not the example house: nothing yet
    assert 'click 1 more' in G.corner_status(_vals(shape='custom', points='0,1',
                                                   closed='false'))
    assert '2 corners, 1 wall, open' in G.corner_status(_vals(shape='custom', points='0,1; 1,1',
                                                              closed='false'))
    line = G.corner_status(_vals(shape='custom', door=0))
    assert '4 corners, 4 walls, closed' in line and 'no doorway' in line
    assert 'doorway 2 bricks in wall 3' in G.corner_status(_vals(shape='custom', door_wall=3))


def test_clicking_corners_keeps_every_wall_square():
    pts = ''
    for x, y in ((0.02, 1.01), (1.3, 1.1), (1.25, 2.4), (-0.05, 2.33)):
        pts = G.add_corner(pts, x, y)
    got = L.parse_points(pts)
    assert len(got) == 4
    for a, b in zip(got, got[1:] + got[:1]):
        assert abs(a[0] - b[0]) < 1e-6 or abs(a[1] - b[1]) < 1e-6
    assert G.drop_corner(pts).count(';') == 2


def test_dragging_a_corner_moves_its_neighbours_so_corners_stay_square():
    pts = '0,1; 1.35,1; 1.35,2.35; 0,2.35'
    assert G.corner_at(pts, 1.34, 1.02, 0.05) == 1
    assert G.corner_at(pts, 0.6, 1.6, 0.05) is None
    moved = L.parse_points(G.move_corner(pts, 2, 1.35 + 2 * STEP, 2.35 + STEP))
    assert moved[2] == pytest.approx((1.35 + 2 * STEP, 2.35 + STEP), abs=1e-3)
    assert moved[1][0] == pytest.approx(moved[2][0])        # wall 2 stays along y
    assert moved[3][1] == pytest.approx(moved[2][1])        # wall 3 stays along x
    assert moved[0] == (0.0, 1.0)
    L.custom_geometry(moved, True)                          # still a valid house


def test_dragging_a_brick_moves_the_whole_building_on_the_grid():
    pts = '0,1; 1.35,1; 1.35,2.35; 0,2.35'
    moved = L.parse_points(G.shift_corners(pts, 0.3, -0.01))
    assert moved[0] == pytest.approx((round(0.3 / STEP) * STEP, 1.0), abs=1e-4)
    assert all(b[0] - a[0] == pytest.approx(moved[0][0]) for a, b in
               zip(L.parse_points(pts), moved))


def test_custom_has_no_drag_handles_and_no_centre_fields():
    assert G.handles(_vals(shape='custom')) == {}
    assert not G.shown('x', 'custom', 'pallet') and not G.shown('yaw_deg', 'custom', 'pallet')
    for key in ('points', 'closed', 'door', 'door_wall'):
        assert G.shown(key, 'custom', 'pallet')
    assert not G.shown('points', 'straight', 'pallet')
    assert G.shown('door', 'room', 'pallet')


def test_clicked_house_goes_to_gazebo_by_its_corners():
    lay = G.plan_values(_vals(shape='custom', closed='false', door=0,
                              points='0,1; 1.35,1; 1.35,2.35'))
    args = dict(a.split(':=', 1) for a in wall_input.launch_arguments(lay, {}))
    assert args['wall_shape'] == 'custom' and args['custom_closed'] == 'false'
    assert args['custom_points'] == '0,1;1.35,1;1.35,2.35'
    assert 'custom_plan' not in args


# ------------------------------------------------------- the robot controls

def test_drive_keys_name_the_way_to_drive():
    """Version 11 replaced 10.3's one-step presses with hold-to-drive
    (test_v11.py has the rest)."""
    assert G.drive_word('w') == G.drive_word('Up') == 'forward'
    assert G.drive_word('s') == G.drive_word('Down') == 'back'
    assert G.drive_word('a') == G.drive_word('Left') == 'left'
    assert G.drive_word('d') == G.drive_word('Right') == 'right'
    assert G.drive_word('q') is None
    for word in ('W', 'S', 'A', 'D', 'N', 'B', 'Up', 'Enter', 'let go'):
        assert word in G.CONTROL_KEYS


def test_move_helper_reads_one_move_per_line():
    assert move_base.parse_serve_line('goal 0.5 -0.25\n', None) == ((0.5, -0.25), None)
    req = {'station': 2, 'x': 1.0, 'y': 2.0}
    assert move_base.parse_serve_line('next', req) == ((1.0, 2.0), None)
    assert move_base.parse_serve_line('next', None)[0] is None
    assert move_base.parse_serve_line('fly 1', None)[0] is None


def test_the_robot_takes_a_move_between_bricks_and_keeps_a_queued_one():
    src = open(os.path.join(PKG, 'brick_arm', 'brick_place.py')).read()
    loop = src[src.index('        while todo:'):]
    assert loop.index('self.take_goal()') < loop.index('self._can_lay(')
    assert 'def manual_move(self, goal)' in src and 'self.move_to(*HOME)' in src
    assert 'self.wait_for_move(todo, waiting, fresh=False)' in src
    # A move sent right after "MOVE THE ROBOT" (while the arm folds up) is
    # kept: old moves are dropped before the ask, never after it.
    wait = src[src.index('    def wait_for_move('):src.index('    def drive_base(')]
    drop = wait.index('self.base_goal = None')
    assert drop < wait.index("MOVE THE ROBOT") < wait.index('self.move_to(*HOME)')
    assert wait.count('self.base_goal = None') == 1


def test_fast_simulation_changes_only_the_real_time_factor():
    lay = L.plan(shape='straight')
    fast = G.command(lay, fast_sim=True)
    assert 'real_time_factor:=0' in fast
    assert not any(a.startswith('real_time_factor') for a in G.command(lay))
    assert not any('speed' in a for a in fast if a.startswith(('joint', 'linear', 'base')))


# ------------------------------------------------------------- faster

def test_speed_choices_are_faster_and_stay_under_the_motor_limits():
    real, fast, fastest = (route.PRESETS[k] for k in ('real', 'fast', 'fastest'))
    assert real == route.DEFAULT == route.Speed(1.5, 200, 200)
    assert fast == route.Speed(4.5, 500, 400) and fastest == route.Speed(8, 800, 500)   # v11
    for sp in route.PRESETS.values():
        assert sp.problem() is None
        for name in route.kinematics.JOINT_NAMES:          # under 90% of every motor
            assert route.joint_speed(name, sp) <= 0.9 * route.kinematics.JOINT_VELOCITY_LIMITS[
                name] + 1e-9
    assert route.preset_of(route.Speed(4.5, 500, 400)) == 'fast'
    assert route.preset_of(route.Speed(4.0, 500, 200)) is None
    assert G.DEFAULT_SPEED == 'fast' and set(G.SPEED_LABELS) == set(route.PRESETS)


def test_faster_speeds_build_sooner_and_reach_gazebo():
    lay = G.plan_values(_vals(shape='custom', door=0, rows=1,
                              points='-0.45,0.9; 0.9,0.9; 0.9,2.025; -0.45,2.025'))
    t = {k: route.estimate(lay, sp) for k, sp in route.PRESETS.items()}
    assert t['real'] > 2.4 * t['fast'] and t['fast'] > 1.4 * t['fastest']
    assert t['real'] / t['fastest'] > 3.5
    scaled = G.scaled_estimate(t['real'], lay, route.PRESETS['fast'])
    assert scaled == pytest.approx(t['fast'], rel=0.15)     # the quick scaling is close
    cmd = G.command(lay, route.PRESETS['fastest'])
    assert 'joint_speed_rpm:=8' in cmd and 'linear_speed:=800' in cmd
    assert 'base_speed:=500' in cmd                       # version 11: the base is faster
    assert not any('speed' in a for a in G.command(lay, route.PRESETS['real']))
    assert G.minutes(90) == '1.5 min' and G.minutes(1200) == '20 min'


# ------------------------------------------------------------- no upload

def test_the_old_drawing_upload_is_gone():
    """The 10.2 drawing import (text plans, CSV, DXF, a tabbed window) stays
    gone. Version 13 brings back one upload: a floor plan picture read into
    the custom shape's corners (floor_plan.py, test_v13)."""
    assert importlib.util.find_spec('brick_arm.drawing_import') is None
    assert not hasattr(Ask, 'drawing')
    launch = open(os.path.join(PKG, 'launch', 'sim.launch.py')).read()
    assert 'plan_file' not in launch and 'drawing_import' not in launch
    gui = open(os.path.join(PKG, 'brick_arm', 'wall_gui.py')).read()
    assert 'drawing_import' not in gui and 'Notebook' not in gui
    assert 'floor_plan' in gui                                   # version 13


# ------------------------------------------------------------- the window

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
    for _ in range(750):              # up to 15 s: a busy full test run plans slowly
        root.update()
        if not app.planner.busy() and app._pending is None and not app.checking:
            break
        root.after(20)
    root.update()


def _key(root, widget, sym):
    widget.focus_force()
    root.update()
    widget.event_generate('<KeyPress>', keysym=sym)
    root.update()


def test_window_is_one_panel_with_a_fixed_help_box_and_controls():
    tk, root = _open()
    try:
        app = G.App(root)
        _settle(app, root)
        names = set()

        def walk(w):
            names.add(w.winfo_class())
            for c in w.winfo_children():
                walk(c)
        walk(root)
        assert 'TNotebook' not in names            # no tabs, no report
        assert len(app.scrollers) == 1
        box = app.shape_help.master
        heights = set()
        for key in (None, 'shape', 'supply_style', 'closed', 'spares'):
            app._show_help(key)
            root.update()
            heights.add(box.winfo_height())
        assert heights == {G.HELP_HEIGHT}           # never grows or shrinks
        assert [b.cget('text') for b in app.jog_btns] == [            # version 11
            'W forward', 'A turn left', 'B build here', 'D turn right', 'S back', 'N next',
            'R tray loaded']                                          # version 13
        assert all('disabled' in b.state() for b in app.jog_btns)    # until it runs
        # the speed choice starts Fast and fills the numbers; typing one says "own"
        assert app.speed() == route.PRESETS['fast']
        app.speed_choice.set(G.SPEED_LABELS['real'])
        root.update()
        assert app.speed() == route.DEFAULT
        app.speed_vars['joint'].set('3')
        root.update()
        assert app.speed_choice.get() == G.OWN_SPEEDS
        app.speed_vars['joint'].set('8')
        app.speed_vars['linear'].set('800')
        app.speed_vars['base'].set('500')
        root.update()
        assert app.speed_choice.get() == G.SPEED_LABELS['fastest']
        for _ in range(200):                     # the build time is worked out
            root.update()
            if 'about' in app.estimate_text.cget('text'):
                break
            root.after(20)
        assert 'real robot:' in app.estimate_text.cget('text')
    finally:
        root.destroy()


def test_window_draws_a_house_from_clicks_on_the_map():
    tk, root = _open()
    try:
        app = G.App(root)
        app.vars['shape'].set('custom')
        _settle(app, root)
        app.clear_corners()
        app.vars['door'].set('0')
        _settle(app, root)
        assert "CAN'T BUILD" in app.status.cget('text')
        for x, y in ((-0.66, 1.0), (0.66, 1.0), (0.66, 2.1), (-0.66, 2.1)):
            u, v = app.map.px(x, y)
            ev = type('E', (), {'x': int(u), 'y': int(v)})()
            app.on_press(ev)
            app.on_release(ev)
            _settle(app, root)
        assert len(L.parse_points(app.vars['points'].get())) == 4
        assert app.lay is not None and app.lay.closed and app.status.cget('text') == 'READY'
        assert 'no doorway' in app.corner_msg.cget('text')
        closed_count = app.lay.count
        app.vars['closed'].set('false')
        _settle(app, root)
        assert app.lay is not None and not app.lay.closed and app.lay.count < closed_count
        app.undo_corner()
        _settle(app, root)
        assert len(L.parse_points(app.vars['points'].get())) == 3
    finally:
        root.destroy()


def test_window_keys_and_buttons_send_moves_at_once():
    tk, root = _open()
    sleeper = subprocess.Popen(['sleep', '60'])
    mover = subprocess.Popen(['cat'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                             bufsize=1)
    try:
        app = G.App(root)
        _settle(app, root)
        _key(root, app.map.c, 'w')                 # not running: nothing is sent
        assert not app.held and 'Build in Gazebo first' in app.run_text.cget('text')
        app.proc, app.mover = sleeper, mover       # as if a build were running
        app._show_alert()
        assert not any('disabled' in b.state() for b in app.jog_btns)
        t = time.monotonic()
        _key(root, app.map.c, 'd')                 # D = turn right, sent at once
        # v12: the slider's driving speed goes first, once
        assert mover.stdout.readline().strip() == 'drive speed 400'
        assert mover.stdout.readline().strip() == 'drive right'
        assert time.monotonic() - t < 1.0          # no new process per press
        end = time.monotonic() + 0.3
        while time.monotonic() < end:              # held: sent again and again
            root.update()
        assert mover.stdout.readline().strip() == 'drive right'
        app.map.c.event_generate('<KeyRelease>', keysym='d')
        end = time.monotonic() + 2
        while app.held and time.monotonic() < end:
            root.update()
        assert not app.held
        line = mover.stdout.readline().strip()
        while line == 'drive right':               # heartbeats sent before the let-go
            line = mover.stdout.readline().strip()
        assert line == 'drive stop'
        entry = app.rows_widgets['spares'][1]      # typing in a box never moves the robot
        _key(root, entry, 's')
        assert not app.held
        _key(root, app.map.c, 'b')                 # B = build from here
        assert mover.stdout.readline().strip() == 'build'
        app._key_time.clear()
        app.move_ask = ('move it', (1.0, 2.0), 2)
        _key(root, app.map.c, 'n')
        assert mover.stdout.readline().strip() == 'next' and app.goal == (1.0, 2.0)
        app._event(('refused', 'move refused: blocked'))
        assert app.goal is None
        app.proc = app.mover = None
    finally:
        sleeper.kill()
        mover.kill()
        root.destroy()
