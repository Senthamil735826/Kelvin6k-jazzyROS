"""wall_gui: plan the build, see it in 3D, then build it in Gazebo.

    ros2 run brick_arm wall_gui

The window opens at a size that fits the screen and every part can be resized:
drag the bar between the panel and the views, and the bar between the map and
the 3D view. On a small screen the panel on the left scrolls.

Left, in tabs:

  * 1. Design: the shape and its size (one standard brick, 215 x 102.5 x 65). For
    a custom shape, type the house as a TEXT PLAN, one character = one brick
    length: # = wall, D = doorway, space = nothing. It is checked and drawn as
    you type; a mistake is marked in red with the line and column, and the
    examples list gives houses to start from;
  * 2. Build and move: speeds, the Gazebo window, tests, and the buttons that
    move the robot between its positions;
  * Report: every brick, the supply and the robot positions in words.

Always at the bottom left: the check (READY / CAN'T BUILD HERE / CAN'T BUILD /
RUNNING / MOVE THE ROBOT / FINISHED / STOPPED), Build in Gazebo, Stop, the
progress bar, and "Move to the next position" when the robot asks to be moved.

Right, top: the site from above. Drag the structure to move it (a custom
house moves by the middle of its front wall), the blue dot to turn it, the
orange square to change its size; hold the mouse over a piece for its details.
Right, bottom: the 3D view (drag to turn it, wheel to zoom) or a side view
from the front or the side with the arm's reach as a see-through dome. While
the robot builds, laid pieces are solid and the rest an outline.

Checks run in the background, so the window never freezes ("CHECKING...").

Needs Tk: sudo apt install python3-tk
"""

import math
import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from collections import OrderedDict

from brick_arm import drive, kinematics, layout, route, tracks
from brick_arm.wall_input import check_layout_module, launch_arguments

# ---- the inputs, without any window (tested on their own) ------------------

FIXED = tuple(sh for sh in layout.SHAPES if sh != 'custom')   # shapes with a size and place
FIELDS = [
    # key, label, kind, default, shapes that use it (None = all)
    ('shape', 'Shape', 'choice', layout.DEFAULT_SHAPE, None),
    # Version 10.3: a custom building is drawn by clicking its corners on the map.
    ('points', 'Corners x,y; ... (m)', 'text', layout.default_custom_points(), ('custom',)),
    ('closed', 'Connect last corner to first', 'check', 'true', ('custom',)),
    ('columns', 'Bricks per course (0=auto)', 'int', 0, FIXED),
    ('rows', 'Courses high (0=auto)', 'int', 0, None),
    ('depth', 'Short side (bricks, 0=auto)', 'int', 0, ('rectangle', 'room')),
    ('radius', 'Bend radius (m)', 'float', layout.DEFAULT_RADIUS, ('curve',)),
    ('opening', 'Arch opening (bricks)', 'int', layout.DEFAULT_OPENING, ('arch',)),
    ('step', 'Arch step (m)', 'float', layout.DEFAULT_STEP, ('arch',)),
    ('door', 'Doorway (bricks, 0 = none)', 'int', layout.DEFAULT_DOOR, ('room', 'custom')),
    ('door_wall', 'Doorway in wall no.', 'int', layout.DEFAULT_DOOR_WALL, ('custom',)),
    ('robot_side', 'Robot stands', 'choice', layout.DEFAULT_ROBOT_SIDE, ('circle',)),
    ('x', 'Centre x (m)', 'float', layout.DEFAULT_X, FIXED),
    ('y', 'Centre y (m)', 'float', layout.DEFAULT_Y, FIXED),
    ('yaw_deg', 'Heading (deg)', 'float', layout.DEFAULT_YAW_DEG,
     ('straight', 'curve', 'box', 'rectangle', 'arch', 'room')),
    ('bond', 'Bond', 'choice', layout.DEFAULT_BOND, FIXED),
    ('supply_style', 'Bricks supplied as', 'choice', layout.DEFAULT_SUPPLY_STYLE, None),
    ('supply_spacing', 'Grid spacing (m, 0=auto)', 'float', 0.0, None),
    ('spares', 'Spare bricks', 'int', layout.DEFAULT_SPARES, None),
]
CHOICES = {'shape': layout.SHAPES, 'bond': layout.BONDS, 'supply_style': layout.SUPPLY_STYLES,
           'robot_side': layout.ROBOT_SIDES}
TEXT_WIDTH = {'points': 24}
SHAPE_HELP = {
    'straight': 'straight wall', 'curve': 'curved wall (arc)', 'circle': 'closed ring',
    'box': 'square enclosure', 'rectangle': 'rectangular enclosure',
    'arch': 'wall with a stepped opening (front view)',
    'room': 'four walls with a doorway',
    'custom': 'your own building: click on the map to put its corners down one after '
              'another (each wall runs along x or y). Tick "Connect last corner to first" '
              'to close it into a house; untick it for an open wall. Doorway 0 = no door. '
              'Drag a purple corner to move it, drag a brick to move the whole building'}
PLAN_KEYS = layout.PLAN_KEYS
FIELD_HELP = {
    'points': 'Custom shape: the corners of the wall centre lines in metres, filled in as '
              'you click the map ("x,y; x,y; ..."). You can also type them. Corners snap to '
              'a half-brick grid so every wall is whole and half bricks.',
    'closed': 'Custom shape: ticked = a wall also runs from the last corner back to the first '
              '(a closed house, at least 4 corners). Not ticked = an open wall that ends at '
              'the last corner. For a house with no door: tick it and set Doorway to 0.',
    'door_wall': 'Custom shape: which wall has the doorway. 1 = from corner 1 to corner 2, '
                 '2 = from corner 2 to corner 3, and so on (the numbers are on the map).',
    'shape': 'What to build: straight or curved wall, circle (ring), box, rectangle, a '
             'wall with an arch opening, a room (four walls with a doorway), or custom '
             '(your own walls: a house, built from more than one robot position).',
    'columns': 'Bricks along one course (for a circle: bricks round the ring; for a box: '
               'per side). 0 = the shape\'s usual size. Or drag the orange square.',
    'rows': 'How many courses (layers) high. 0 = the shape\'s usual height.',
    'depth': 'Rectangle or room: bricks along the short sides. 0 = usual (rectangle 3, '
             'room 4).',
    'door': 'Room or custom: width of the doorway in bricks; 0 = no doorway. Room: in the '
            'middle of the wall that faces the robot. Custom: in the wall chosen below.',
    'radius': 'Curved wall only: radius of the bend in metres (negative bends the other way).',
    'opening': 'Arch only: width of the opening at the bottom, in bricks.',
    'step': 'Arch only: how far each course steps in over the opening (0.01-0.055 m).',
    'robot_side': 'Circle only: "inside" builds the ring round the robot, "outside" builds '
                  'it beside the robot.',
    'x': 'Centre of the structure, metres from where the robot starts (0, 0). Or drag it on '
         'the map.',
    'y': 'Centre of the structure, metres from where the robot starts (0, 0). Or drag it on '
         'the map.',
    'yaw_deg': 'Which way the structure faces, in degrees. Or drag the blue dot, or use the '
               'mouse wheel over the map.',
    'bond': '"running": each course shifted half a brick (strong, uses half bricks). '
            '"stack": bricks straight above each other (not for a room).',
    'supply_style': 'Where the bricks wait: "pallet" = full pallets, 8 layers high; '
                    '"pile" = a heap on the ground, each layer crossed over the one below, '
                    'every brick a little off line; "grid" = one per spot on the ground; '
                    '"tray" (custom shapes) = the bricks ride on a tray on the robot, so it '
                    'builds from wherever it starts; when the tray is empty it stops and '
                    'asks for it to be loaded from the delivery pallets (press R when done).',
    'supply_spacing': 'Grid supply only: distance between the bricks waiting on the ground.',
    'speed': 'How fast the arm moves. Real robot = the real arm\'s speeds (joints 1.5 rpm, '
             'straight moves 200 mm/s). Fast (4.5 rpm, 500 mm/s) builds about 2.7 times '
             'sooner, Fastest (8 rpm, 800 mm/s) about 4 times; every move still speeds up '
             'and slows down smoothly, under the motors\' limits. Or type your own below.',
    'fast_sim': 'Gazebo runs as fast as this computer can (real_time_factor:=0) instead of '
                'in real time. The robot moves the same (at the speed chosen above); the '
                'build is just over sooner on your clock. Untick it to watch in real time.',
    'start': 'Version 12: Auto = the robot chooses which brick to lay first. Manual = click a '
             'brick on the plan: the robot drives to where it reaches that brick, lays it '
             'first, then goes on round each course from there (an open wall: to its end, '
             'then back the other way).',
    'auto_move': 'Ticked: when everything in reach is built the robot drives to its next '
                 'position by itself. Not ticked: it stops and asks; press N or "next".',
    'spares': f'Extra whole bricks ready for repairs (0-{layout.MAX_SPARES}), used if one is '
              f'dropped or tips over. The pallets and the heap also hold stock bricks.',
}


def defaults():
    return {key: default for key, _, _, default, _ in FIELDS}


def used_by(key, shape):
    shapes = next(f[4] for f in FIELDS if f[0] == key)
    return shapes is None or shape in shapes


def shown(key, shape, supply_style):
    """Whether the form shows this field: the shape uses it, the grid
    spacing only for a grid supply."""
    if key == 'supply_spacing' and str(supply_style).lower() != 'grid':
        return False
    return used_by(key, shape)


def convert(values):
    """Text from the form -> typed values. Raises ValueError naming the field."""
    out = {}
    for key, label, kind, _, _ in FIELDS:
        text = str(values[key]).strip()
        if kind == 'choice':
            out[key] = text.lower()
            continue
        if kind == 'check':
            out[key] = text.lower() in ('1', 'true', 'yes', 'on')
            continue
        if kind == 'text':
            out[key] = text
            continue
        try:
            number = float(text)
        except ValueError:
            raise ValueError(f'{label}: "{text}" is not a number') from None
        if kind == 'int':
            if number != int(number):
                raise ValueError(f'{label}: "{text}" must be a whole number')
            number = int(number)
        out[key] = number
    out['brick'] = layout.DEFAULT_BRICK     # version 10.2: one standard brick
    # Version 10.3: a custom building comes from the corners clicked on the map.
    # Version 13: an uploaded floor plan brings its doorways ("wall:bricks:centre").
    out['doors'], out['plan_text'] = str(values.get('doors') or '').strip(), ''
    if out['shape'] != 'custom':
        out['doors'] = ''
        out['points'], out['closed'], out['door_wall'] = '', True, layout.DEFAULT_DOOR_WALL
    elif not out['points'].strip(' ;'):
        # (layout reads no corners as its example house: here it means "none yet")
        raise ValueError('No corners yet: click on the map to put down the corners of your '
                         'building, or press "Example house"')
    return out


def corner_status(vals):
    """One line about the clicked corners: how many, open or closed, and
    what is still missing."""
    try:
        pts = layout.parse_points(vals['points'])
    except layout.LayoutError as exc:
        return str(exc)
    n, closed = len(pts), bool(vals['closed'])
    need = 4 if closed else 2
    if n < need:
        return (f'{n} corner{"s" if n != 1 else ""}: click {need - n} more on the map '
                f'({"a closed house needs 4" if closed else "an open wall needs 2"}).')
    walls = n if closed else n - 1
    door = int(vals.get('door') or 0)
    shape = ('closed (last corner joined to the first)' if closed
             else 'open (ends at the last corner)')
    where = (f'doorway {door} bricks in wall {int(vals.get("door_wall") or 1)}' if door
             else 'no doorway')
    return f'{n} corners, {walls} wall{"s" if walls != 1 else ""}, {shape}, {where}.'


def plan_values(values):
    """layout.plan() for the typed form values (LayoutError if it can't be built)."""
    return layout.plan(**{k: values[k] for k in PLAN_KEYS})


def summary(lay):
    return [layout.describe(lay)] + layout.brick_report(lay) + layout.station_report(lay)


class Check:
    """What the window shows for one set of inputs: status word and text,
    the layout (when it can be built where it is), the layout moved into reach
    (when it can't), and the report lines."""

    def __init__(self, status, text, lay=None, fitted=None, lines=()):
        self.status, self.text, self.lay, self.fitted = status, text, lay, fitted
        self.lines = list(lines)


def evaluate(vals):
    """Check typed form values (the slow part: planning the supply, a pile
    included, and searching for a place in reach). Runs off the window's
    thread; returns a Check."""
    try:
        lay = plan_values(vals)
    except layout.ReachError as exc:
        try:
            fitted, _ = layout.fit(**vals)
        except layout.LayoutError as why:
            return Check("CAN'T BUILD", str(why),
                         lines=[f"Can't build this anywhere within reach: {why}."])
        where = f'({fitted.wall_x:g}, {fitted.wall_y:g})' + (
            '' if fitted.shape == 'circle' else
            f', heading {math.degrees(fitted.wall_yaw):g} deg')
        return Check("CAN'T BUILD HERE",
                     f'{exc}. It fits at {where}: press "Move into reach".', fitted=fitted,
                     lines=[f"Out of reach where it is: {exc}.",
                            f'It fits if centred at {where} - press "Move into reach".'])
    except (ValueError, layout.LayoutError) as exc:
        return Check("CAN'T BUILD", str(exc), lines=[f"Can't build this: {exc}."])
    return Check('READY', f'{lay.count} pieces in {lay.rows} course(s), all within reach. '
                          f'Press "Build in Gazebo".', lay=lay,
                 lines=summary(lay) + ['Courses:']
                 + ['  ' + line for line in course_lines(lay)])


class Planner:
    """Runs evaluate() in one background thread so the window stays smooth.
    request() always wins over older requests: their results are dropped.
    Results are kept (last 64 inputs), so going back to an earlier input is
    instant."""

    def __init__(self, work=evaluate, keep=64):
        self.work, self.keep = work, keep
        self.results = queue.Queue()
        self._cache = OrderedDict()
        self._lock = threading.Lock()
        self._wanted = None
        self._busy = False
        self.generation = 0

    def request(self, vals):
        """Ask for a check of vals. True if the answer was ready at once."""
        key = tuple(sorted(vals.items()))
        with self._lock:
            self.generation += 1
            gen = self.generation
            if key in self._cache:
                self._cache.move_to_end(key)
                self._wanted = None
                self.results.put((gen, self._cache[key]))
                return True
            self._wanted = (gen, key, dict(vals))
            if not self._busy:
                self._busy = True
                threading.Thread(target=self._run, daemon=True).start()
        return False

    def _run(self):
        while True:
            with self._lock:
                job, self._wanted = self._wanted, None
                if job is None:
                    self._busy = False
                    return
            gen, key, vals = job
            try:
                result = self.work(vals)
            except Exception as exc:          # noqa: BLE001 - shown in the window
                result = Check("CAN'T BUILD", f'the check failed: {exc}')
            with self._lock:
                self._cache[key] = result
                while len(self._cache) > self.keep:
                    self._cache.popitem(last=False)
            self.results.put((gen, result))

    def latest(self):
        """The answer to the newest request if it has arrived, else None."""
        found = None
        while True:
            try:
                gen, result = self.results.get_nowait()
            except queue.Empty:
                return found
            if gen == self.generation:
                found = result

    def busy(self):
        with self._lock:
            return self._busy


def course_lines(lay):
    """One line per course: height and what it is made of."""
    out = []
    for c in range(lay.rows):
        pieces = [s for s in lay.slots if s.course == c]
        kinds = [layout.piece_kind(s.length) for s in pieces]
        parts = [f'{kinds.count(k)} {k}' for k in ('full', 'half', 'cut') if kinds.count(k)]
        first = lay.slots.index(pieces[0]) + 1
        out.append(f'course {c + 1}: {len(pieces)} pieces ({", ".join(parts)}), top at '
                   f'{(c + 1) * layout.BRICK_HEIGHT:.3f} m, laid {first}-{first + len(pieces) - 1}')
    return out


def slot_info(lay, i):
    """Hover text for slot i (0-based)."""
    s = lay.slots[i]
    n = i + 1
    heading = (math.degrees(s.yaw) + 90) % 180 - 90
    zone = next((z for z in lay.zones if n in z.bricks), None)
    where = ''
    if zone:
        k = zone.bricks.index(n)
        where = (f'; comes from the {"BLUE" if zone.name == "full" else "ORANGE"} area, '
                 f'row {k // zone.columns + 1}, column {k % zone.columns + 1}')
    return (f'piece {n} of {lay.count} (course {s.course + 1}): '
            f'{layout.piece_kind(s.length)} brick, {s.length * 100:.1f} cm, centre '
            f'({s.x:.3f}, {s.y:.3f}, {s.z:.3f}) m, heading {heading:.1f} deg, '
            f'{math.hypot(s.x, s.y):.2f} m from the robot{where}')


def supply_info(lay, n):
    x, y, z, _ = lay.supply_pose(n)
    use = (f'laid as piece {n} (course {lay.slots[n - 1].course + 1})' if n <= lay.count
           else 'spare')
    where = f'({x:.3f}, {y:.3f})'
    p = lay.pallet_of(n)
    if p is not None:
        layer = round((z - layout.pallet_layer_z(0)) / (layout.BRICK_HEIGHT
                                                        + layout.PALLET_SPAWN_GAP)) + 1
        where += f' on a pallet, layer {layer} of {p.layers}'
    return (f'supply brick {n}: {layout.piece_kind(lay.piece_length(n))}, '
            f'{lay.piece_length(n) * 100:.1f} cm, waiting at {where}; {use}')


def stack_tops(lay, taken=()):
    """For every supply spot (stacked bricks share one), the brick on top that
    is still waiting (None when the spot is empty) and how many wait there.
    taken = supply brick numbers already picked up.
    [(x, y, yaw, length, top brick or None, waiting, deepest brick)]."""
    spots = {}
    for n in range(1, lay.supply_count + 1):
        x, y, _, yaw = lay.supply_pose(n)
        spots.setdefault((round(x, 3), round(y, 3)), []).append(n)
    out = []
    for (x, y), bricks in spots.items():
        waiting = [n for n in bricks if n not in taken]
        top = min(waiting) if waiting else None
        out.append((x, y, lay.supply_heading(bricks[0]), lay.piece_length(bricks[0]),
                    top, len(waiting), max(bricks)))
    # Lowest first, so a brick lying across others in a heap is drawn over them.
    return sorted(out, key=lambda t: lay.supply_height(t[6]))


def snap(v, step=0.05):
    return round(round(v / step) * step, 3)


# ---- dragging the structure on the map (no window needed: tested) ---------

HANDLE_GAP = 0.10          # m beyond the end of the structure: the size handle
TURN_ARM = 0.35            # m from the centre: the turn handle
DRAG_SNAP = 0.01           # m: centre positions while dragging
TURN_SNAP = 5.0            # deg: headings while dragging


def _extent(vals):
    """How far the structure reaches from its centre along its heading (m),
    from layout.footprint(); None if the inputs are invalid."""
    pieces = layout.footprint(**{k: vals[k] for k in PLAN_KEYS if k in vals})
    if not pieces:
        return None
    x, y = float(vals['x']), float(vals['y'])
    shape = layout.shape_name(vals['shape'])
    yaw = 0.0 if shape == 'circle' else math.radians(float(vals['yaw_deg']))
    ux, uy = math.cos(yaw), math.sin(yaw)
    return max(abs((px - x) * ux + (py - y) * uy) + length / 2
               for px, py, _z, _yaw, length, _ok in pieces)


def handles(vals):
    """Map handles for the typed values: {'move': (x, y), 'size': (x, y),
    'turn': (x, y)} (no 'turn' for a circle; no 'size' if the inputs are
    invalid). Drag 'move' (or any piece) to move the structure, 'turn' to
    turn it, 'size' to make it longer or shorter."""
    shape = layout.shape_name(vals['shape'])
    if shape == 'custom':
        return {}                 # drawn by its corners: click the map to add one
    x, y = float(vals['x']), float(vals['y'])
    out = {'move': (x, y)}
    yaw = 0.0 if shape == 'circle' else math.radians(float(vals['yaw_deg']))
    ext = _extent(vals)
    if ext is not None:
        out['size'] = (x + (ext + HANDLE_GAP) * math.cos(yaw),
                       y + (ext + HANDLE_GAP) * math.sin(yaw))
    if shape != 'circle':
        out['turn'] = (x - TURN_ARM * math.sin(yaw), y + TURN_ARM * math.cos(yaw))
    return out


def handle_at(vals, x, y, radius):
    """The handle within `radius` m of (x, y), or None ('size' and 'turn'
    win over 'move' when they overlap)."""
    try:
        found = handles(vals)
    except (ValueError, KeyError):
        return None
    for name in ('size', 'turn', 'move'):
        if name in found and math.dist(found[name], (x, y)) <= radius:
            return name
    return None


def size_columns(shape, robot_side=layout.DEFAULT_ROBOT_SIDE):
    """The smallest bricks-per-course a shape takes."""
    return {'circle': layout.circle_min_columns(robot_side), 'arch': 4, 'box': 2,
            'rectangle': 2}.get(layout.shape_name(shape), 1)


def drag_update(vals, handle, x, y, grab=(0.0, 0.0)):
    """Form values to change when `handle` is dragged to (x, y) on the map.
    grab = where on the structure it was picked up, relative to its centre."""
    shape = layout.shape_name(vals['shape'])
    if handle == 'move':
        return {'x': snap(x - grab[0], DRAG_SNAP), 'y': snap(y - grab[1], DRAG_SNAP)}
    cx, cy = float(vals['x']), float(vals['y'])
    if handle == 'turn':
        deg = math.degrees(math.atan2(y - cy, x - cx)) - 90.0
        deg = round(deg / TURN_SNAP) * TURN_SNAP
        return {'yaw_deg': (deg + 180) % 360 - 180}
    if handle == 'size':
        yaw = 0.0 if shape == 'circle' else math.radians(float(vals['yaw_deg']))
        want = (x - cx) * math.cos(yaw) + (y - cy) * math.sin(yaw) - HANDLE_GAP
        best = None
        side = vals.get('robot_side', layout.DEFAULT_ROBOT_SIDE)
        for c in range(size_columns(shape, side), layout.MAX_COLUMNS + 1):
            ext = _extent(dict(vals, columns=c))
            if ext is None:
                continue
            if best is None or abs(ext - want) < best[0]:
                best = (abs(ext - want), c)
        return {} if best is None else {'columns': best[1]}
    return {}


def add_corner(points, x, y, step=None):
    """The custom-shape corner text with a corner added where the map was
    clicked: snapped to the half-brick grid and lined up with the last corner
    along x or along y (whichever is nearer), so every wall is square."""
    step = step or layout.custom_grid()
    try:
        pts = layout.parse_points(points)
    except layout.LayoutError:
        pts = []
    if pts:
        x0, y0 = pts[0]
        sx = round(x0 + round((x - x0) / step) * step, 4)
        sy = round(y0 + round((y - y0) / step) * step, 4)
        lx, ly = pts[-1]
        if abs(sx - lx) >= abs(sy - ly):
            sy = ly
        else:
            sx = lx
        if (sx, sy) == (lx, ly):
            return layout.points_text(pts)
    else:
        sx, sy = snap(x), snap(y)
    return layout.points_text(pts + [(sx, sy)])


def drop_corner(points):
    """The corner text without its last corner."""
    try:
        pts = layout.parse_points(points)
    except layout.LayoutError:
        return ''
    return layout.points_text(pts[:-1])


def corner_at(points, x, y, radius):
    """Index of the corner within `radius` m of (x, y), or None."""
    try:
        pts = layout.parse_points(points)
    except layout.LayoutError:
        return None
    near = [(math.dist(p, (x, y)), k) for k, p in enumerate(pts)]
    near = [n for n in near if n[0] <= radius]
    return min(near)[1] if near else None


def move_corner(points, k, x, y, closed=True, step=None):
    """The corner text with corner k dragged to (x, y): snapped to the
    half-brick grid, and its neighbours moved along with it so the walls
    either side stay along x or y (square corners)."""
    step = step or layout.custom_grid()
    try:
        pts = layout.parse_points(points)
    except layout.LayoutError:
        return points
    if not 0 <= k < len(pts):
        return points
    x0, y0 = pts[0] if k else pts[-1] if len(pts) > 1 else (0.0, 0.0)
    sx = round(x0 + round((x - x0) / step) * step, 4)
    sy = round(y0 + round((y - y0) / step) * step, 4)
    old = pts[k]
    out = list(pts)
    n = len(pts)
    near = [j for j in (k - 1, k + 1) if 0 <= j < n or (closed and n > 2)]
    for j in {j % n for j in near if j % n != k}:
        jx, jy = pts[j]
        if abs(jy - old[1]) < 1e-6 and abs(jx - old[0]) >= 1e-6:    # wall along x
            out[j] = (jx, sy)
        elif abs(jx - old[0]) < 1e-6:                                # wall along y
            out[j] = (sx, jy)
    out[k] = (sx, sy)
    return layout.points_text(out)


def shift_corners(points, dx, dy, step=None):
    """The corner text with every corner moved by (dx, dy), in whole steps
    of the half-brick grid (the whole building moves)."""
    step = step or layout.custom_grid()
    try:
        pts = layout.parse_points(points)
    except layout.LayoutError:
        return points
    ddx, ddy = round(dx / step) * step, round(dy / step) * step
    return layout.points_text([(round(px + ddx, 4), round(py + ddy, 4)) for px, py in pts])


START_COLOUR = '#d0006f'


def start_slot_for(lay, pick):
    """The starting brick (bottom-course slot index) for the point the user
    clicked on the plan, or None (version 12). The point, not the index, is
    kept, so the choice stays put while the plan is edited."""
    if lay is None or pick is None:
        return None
    return layout.start_slot_at(lay, *pick)


def drive_word(keysym):
    """The drive word (drive.py) for a key, or None."""
    return DRIVE_KEYS.get((keysym or '').lower())


SPEED_LABELS = {          # version 10.3: the speed choices in the window
    'real': 'Real robot: joints 1.5 rpm, lines and base 200 mm/s',
    'fast': 'Fast: joints 4.5 rpm, lines 500, base 400 mm/s',
    'fastest': 'Fastest: joints 8 rpm, lines 800, base 500 mm/s',
}
OWN_SPEEDS = 'Own speeds (typed below)'
DEFAULT_SPEED = 'fast'    # the window starts fast; Real robot is one click away


def scaled_estimate(real_seconds, lay, speed):
    """The build time at `speed`, from the accurate (route-optimised) time at
    the real robot's speed: scaled by how much faster the quick estimate is
    at `speed` than at the real speed (milliseconds, not a second)."""
    if speed == route.DEFAULT:
        return real_seconds
    quick = route.estimate(lay, speed, optimise=False)
    quick_real = route.estimate(lay, route.DEFAULT, optimise=False)
    return real_seconds * quick / quick_real if quick_real else real_seconds


def minutes(seconds):
    m = seconds / 60
    return f'{m:.0f} min' if m >= 10 else f'{m:.1f} min'


def speed_options(speed):
    """Launch options for the speeds that differ from the real robot's
    (the launch file's defaults)."""
    out = {}
    if abs(speed.joint_rpm - route.DEFAULT.joint_rpm) > 1e-9:
        out['joint_speed_rpm'] = f'{speed.joint_rpm:g}'
    if abs(speed.linear_mm_s - route.DEFAULT.linear_mm_s) > 1e-9:
        out['linear_speed'] = f'{speed.linear_mm_s:g}'
    if abs(speed.base_mm_s - route.DEFAULT.base_mm_s) > 1e-9:
        out['base_speed'] = f'{speed.base_mm_s:g}'
    return out


def command(lay, speed=route.DEFAULT, gui=True, fault='', supply_test='', auto_move=False,
            fast_sim=False, start_slot=None):
    """The launch command for this plan. speed: a route.Speed. fast_sim:
    Gazebo runs as fast as the computer can (real_time_factor:=0): the
    robot's own speeds are the same, the build just takes less of your
    time. start_slot (version 12): the starting brick (slot index, 0-based)
    the user picked; None = automatic."""
    options = dict(speed_options(speed), auto_fit='false')
    if start_slot is not None and 0 <= start_slot < lay.count:
        options['start_slot'] = str(start_slot + 1)
    if fast_sim:
        options['real_time_factor'] = '0'
    if auto_move:
        options['auto_move'] = 'true'
    if not gui:
        options['gui'] = 'false'
    if fault:
        options['fault_test'] = fault
    if supply_test:
        options['supply_test'] = supply_test
    return ['ros2', 'launch', 'brick_arm', 'sim.launch.py'] + launch_arguments(lay, options)


PROGRESS = re.compile(r'\[(\d+)/(\d+)\] (?:slot (\d+): )?brick (\d+) placed ([\d.]+) mm '
                      r'and ([\d.]+) deg')
TRYING = re.compile(r'\[(\d+)/(\d+)\] (?:slot \d+, )?course (\d+), piece (\d+)')
MOVE_ASK = re.compile(r'MOVE THE ROBOT: (.*)')
TRAY_ASK = re.compile(r'LOAD THE TRAY: (.*)')       # version 13
TRAY_DONE = re.compile(r'tray loaded: (.*)')
MOVE_TO = re.compile(r'position (\d+) of (\d+) at \((-?[\d.]+), (-?[\d.]+)\)')
BASE_AT = re.compile(r'base at \((-?[\d.]+), (-?[\d.]+)\)(?:, heading (-?[\d.]+) deg)?')
DRIVING = re.compile(r'driving ([a-z ]+) from \((-?[\d.]+), (-?[\d.]+)\), facing (-?\d+) deg at '
                     r'(\d+) mm/s real time(?:; Gazebo runs at ([\d.]+) x real time)?')
SPEED_SET = re.compile(r'driving speed set to ([\d.]+) mm/s')
GRASP = re.compile(r'brick (\d+) \(try \d+/\d+\): lies at .* turned (-?[\d.]+) deg')


def parse_line(line):
    """Turn one line of the simulation's log into an event for the window,
    or None: ('placed', done, total, error_mm, supply brick, slot index or
    None), ('working', text), ('finished', text), ('stopped', text),
    ('failed', text), ('note', text), ('move', text, (x, y) or None, position
    no.), ('base', x, y, heading deg), ('refused', text); version 12:
    ('driving', words, x, y, heading deg, real mm/s, Gazebo's real-time
    factor or None), ('speed', mm/s); version 13: ('tray', text) when it
    waits for the tray to be loaded, ('tray_done', text)."""
    m = PROGRESS.search(line)
    if m:
        return ('placed', int(m.group(1)), int(m.group(2)), float(m.group(5)),
                int(m.group(4)), int(m.group(3)) - 1 if m.group(3) else None)
    m = TRAY_ASK.search(line)
    if m:
        return ('tray', m.group(1).strip())
    m = TRAY_DONE.search(line)
    if m and '[brick_place]' in line:
        return ('tray_done', m.group(1).strip())
    m = MOVE_ASK.search(line)
    if m:
        to = MOVE_TO.search(m.group(1))
        return ('move', m.group(1).strip(),
                (float(to.group(3)), float(to.group(4))) if to else None,
                int(to.group(1)) if to else None)
    m = DRIVING.search(line)
    if m and '[brick_place]' in line:              # version 12: driving by hand, real time
        return ('driving', m.group(1), float(m.group(2)), float(m.group(3)),
                float(m.group(4)), float(m.group(5)), float(m.group(6)) if m.group(6) else None)
    m = SPEED_SET.search(line)
    if m and '[brick_place]' in line:
        return ('speed', float(m.group(1)))
    m = BASE_AT.search(line)
    if m and '[brick_place]' in line:
        return ('base', float(m.group(1)), float(m.group(2)),
                float(m.group(3)) if m.group(3) else 0.0)
    if 'move refused' in line or 'base move failed' in line:
        return ('refused', line.split('[brick_place]: ')[-1].strip())
    if 'driving the base' in line or 'to face square to the site' in line:
        return ('note', line.split('[brick_place]: ')[-1].strip())
    m = GRASP.search(line)
    if m:
        return ('working', f'brick {m.group(1)}: lined the gripper up with it '
                           f'({m.group(2)} deg)')
    m = TRYING.search(line)
    if m:
        return ('working', f'piece {m.group(1)}/{m.group(2)}: course {m.group(3)}, '
                           f'piece {m.group(4)}')
    if 'structure finished in' in line:
        return ('finished', line.split('[brick_place]: ')[-1].strip())
    if 'STOPPED - needs attention' in line:
        return ('stopped', line.split('needs attention: ')[-1].strip())
    if 'cannot build this structure' in line or 'process has died' in line:
        return ('failed', line.split('] ')[-1].strip())
    if 'repair:' in line or 'is misplaced' in line or 'is missing' in line:
        return ('note', line.split('[brick_place]: ')[-1].strip())
    return None


# ---- drawing ---------------------------------------------------------------

PIECE_COLOURS = {'full': '#b5533c', 'half': '#e8913a', 'cut': '#e0c040'}
ZONE_FILL = {'full': '#c9d8f2', 'half': '#fbe0bd'}
ZONE_EDGE = {'full': '#3464b4', 'half': '#e08a1a'}
PALLET_FILL, PALLET_EDGE = '#e3c79a', '#8a6232'
STOCK_FILL, STOCK_EDGE = '#c9a59a', '#8c6d63'   # bricks delivered but not used
VIEW = 2.3          # the map starts showing -VIEW..VIEW m in x and y
MAX_VIEW = 5.0      # zoomed out as far as -5..5 m (a house and the base's travel)
MIN_VIEW = 0.8      # zoomed in as far as -0.8..0.8 m
STATION_COLOUR = '#e07b10'   # orange: the robot's next positions
GUIDE_COLOUR = '#2f7fd8'     # blue dashes: an uploaded plan's inside walls (version 13)
DOME_FILL, DOME_EDGE = '#9fd0f0', '#2a7ab8'   # side view: the see-through reach dome
ZOOM_STEP = 1.25
STATUS_COLOURS = {'READY': '#1d7a32', "CAN'T BUILD HERE": '#b35c00', 'CHECKING...': '#6b6b6b',
                  'MOVING': '#6b6b6b', 'MOVE THE ROBOT': STATION_COLOUR,
                  "CAN'T BUILD": '#c00000', 'RUNNING': '#1f4fb0', 'FINISHED': '#1d7a32',
                  'STOPPED': '#c00000', 'STARTING': '#1f4fb0'}


class MapView:
    """Top view of the site on a Tk canvas, world metres <-> pixels."""

    def __init__(self, canvas, size, view=VIEW):
        self.c = canvas
        self.size = size                      # the smaller side (px)
        self.w = self.h = size                # the canvas (px): any shape
        self.centre = (0.0, 0.0)              # the world point in the middle of the map
        self.items = {}           # canvas item -> ('slot', i) / ('supply', n)
        self.base = (0.0, 0.0)    # where the robot's base stands now
        self.heading = 0.0        # which way its chassis faces (rad)
        self.set_view(view)

    def set_view(self, view):
        """Show -view..view m round the start (clamped to MIN_VIEW..MAX_VIEW)."""
        self.view = min(MAX_VIEW, max(MIN_VIEW, view))
        self.scale = self.size / (2 * self.view)

    def resize(self, width, height=None):
        self.w = max(100, int(width))
        self.h = max(100, int(height if height is not None else width))
        self.size = min(self.w, self.h)
        self.set_view(self.view)

    def px(self, x, y):
        cx, cy = self.centre
        return (self.w / 2 + (x - cx) * self.scale, self.h / 2 - (y - cy) * self.scale)

    def world(self, u, v):
        cx, cy = self.centre
        return ((u - self.w / 2) / self.scale + cx, (self.h / 2 - v) / self.scale + cy)

    def detail(self):
        """True when zoomed in far enough for numbers on the bricks."""
        return layout.BRICK_LENGTH * self.scale >= 24

    def rect(self, x, y, yaw, length, brick_width, **kw):
        pts = []
        for corner in layout.rect_corners(x, y, yaw, length, brick_width):
            pts += self.px(*corner)
        return self.c.create_polygon(pts, **kw)

    def circle(self, r, centre=(0.0, 0.0), **kw):
        x, y = centre
        return self.c.create_oval(*self.px(x - r, y + r), *self.px(x + r, y - r), **kw)

    def draw_site(self):
        c = self.c
        (x0, y1), (x1, y0) = self.world(0, 0), self.world(self.w, self.h)
        step = 0.5 if self.scale > 40 else 1.0
        # labels along the left and bottom edges, so they never sit under the plan
        lx, ly = self.world(4, self.h - 4)
        for i in range(math.floor(x0 / step), math.ceil(x1 / step) + 1):   # grid across
            g = i * step
            c.create_line(*self.px(g, y0), *self.px(g, y1),
                          fill='#9a9a9a' if i == 0 else '#e8e8e8')
            if abs(g - round(g)) < 1e-9:
                c.create_text(*self.px(g, ly), text=f'{g:g} m', fill='#999', anchor='s',
                              font=('TkDefaultFont', 7))
        for i in range(math.floor(y0 / step), math.ceil(y1 / step) + 1):   # grid up
            g = i * step
            c.create_line(*self.px(x0, g), *self.px(x1, g),
                          fill='#9a9a9a' if i == 0 else '#e8e8e8')
            if abs(g - round(g)) < 1e-9:
                c.create_text(*self.px(lx, g), text=f'{g:g} m', fill='#999', anchor='w',
                              font=('TkDefaultFont', 7))
        near, far = layout.reach_band(layout.resting_height(0))
        bx, by = self.base
        # Reach band on the ground: shaded ring between near and far.
        self.circle(far, fill='#d9f2df', outline='#2e9e4e', width=2, centre=self.base)
        self.circle(near, fill='white', outline='#2e9e4e', dash=(4, 3), centre=self.base)
        self.circle(layout.WALL_MIN_RADIUS, outline='#d04040', dash=(3, 3), centre=self.base)
        # Below the reach circle, clear of the structure and its drag handles.
        c.create_text(*self.px(bx, by - far - 0.04), anchor='n', fill='#2e7e40',
                      text=f'gripper reaches {near:.2f}-{far:.2f} m on the ground')
        self.robot(bx, by, fill='#555', text='robot', heading=self.heading)

    def _box(self, x, y, yaw, size_x, size_y, **kw):
        pts = []
        for corner in layout.rect_corners(x, y, yaw, size_x, size_y):
            pts += self.px(*corner)
        return self.c.create_polygon(pts, **kw)

    def robot(self, x, y, fill='#555', outline='', text='', dash=(), heading=0.0):
        """The tracked base seen from above (version 12): two tracks and the
        deck over them (turned to `heading`, rad), the pedestal, and an
        arrow for its front."""
        c = self.c
        ch, sh = math.cos(heading), math.sin(heading)
        for k in (0, 1):                                    # the two tracks, with cleats
            wy = tracks.side_y(k)
            tx, ty = x - wy * sh, y + wy * ch
            self._box(tx, ty, heading, tracks.LENGTH, tracks.BELT_WIDTH,
                      fill='#1a1a1a' if not dash else '', outline='#111', dash=dash)
            if not dash and self.detail():
                for j in range(9):
                    a = -tracks.LENGTH / 2 + (j + 0.5) * tracks.LENGTH / 9
                    hw = tracks.BELT_WIDTH / 2
                    c.create_line(*self.px(tx + a * ch + hw * sh, ty + a * sh - hw * ch),
                                  *self.px(tx + a * ch - hw * sh, ty + a * sh + hw * ch),
                                  fill='#555')
        self._box(x, y, heading, 0.50, 0.29, fill=fill if not dash else '',
                  outline=outline or '#333', dash=dash, width=1 if not dash else 2)
        if not dash:
            c.create_line(*self.px(x + 0.18 * ch, y + 0.18 * sh),
                          *self.px(x + 0.3 * ch, y + 0.3 * sh), fill='#ffd040', width=2,
                          arrow='last')
        if not dash:
            c.create_oval(*self.px(x - 0.12, y + 0.12), *self.px(x + 0.12, y - 0.12),
                          fill='#888', outline='')
        if text:
            c.create_text(*self.px(x, y), text=text, fill='white' if not dash else outline,
                          font=('TkDefaultFont', 8, 'bold'))

    def draw_stations(self, lay):
        """The robot's later positions (orange outlines, numbered), the way
        there (dashed) and the reach from each (dashed ring)."""
        if lay is None or len(lay.stations) < 2:
            return
        far = layout.reach_band(layout.resting_height(0))[1]
        here = (0.0, 0.0)
        for k, (x, y) in enumerate(lay.stations):
            pts = [here] + list(lay.station_paths[k] if k < len(lay.station_paths) else ())
            for a, b in zip(pts, pts[1:]):
                self.c.create_line(*self.px(*a), *self.px(*b), fill=STATION_COLOUR, dash=(6, 4),
                                   width=2, arrow='last')
            if k:
                self.circle(far, outline=STATION_COLOUR, dash=(2, 4), centre=(x, y))
                self.robot(x, y, outline=STATION_COLOUR, text=str(k + 1), dash=(4, 2))
            here = (x, y)

    def draw_preview(self, pieces, centre, message=None):
        """Instant outline while dragging: the pieces from layout.footprint()
        (red where out of reach), no supply; the full check follows."""
        c = self.c
        c.delete('all')
        self.items = {}
        self.draw_site()
        for x, y, _z, yaw, length, ok in pieces:
            self.rect(x, y, yaw, length, layout.BRICK_WIDTH,
                      fill=PIECE_COLOURS[layout.piece_kind(length)] if ok else '#ffd6d6',
                      outline='#222' if ok else '#e00000', width=1 if ok else 2)
        if centre:
            x, y = centre
            c.create_oval(*self.px(x - 0.03, y + 0.03), *self.px(x + 0.03, y - 0.03),
                          outline='red', width=2)
        if message:
            c.create_text(10, 10, text=message, anchor='nw', fill='#444',
                          width=self.size - 20)

    def fit_view(self, lay):
        """Zoom so the robot, the structure and its supply fill the map."""
        pts = [(0.4, 0.4), (-0.4, -0.4)]
        if lay is not None:
            pts += [(s.x, s.y) for s in lay.slots] + list(lay.supply)
            pts += [(x + d, y + d) for x, y in lay.stations for d in (-0.4, 0.4)]
            pts += [(b[0], b[1]) for b in lay.stock]
            for p in lay.pallets:
                pts += p.corners()
        far = layout.reach_band(layout.resting_height(0))[1]
        pts += [(self.base[0] + far * dx, self.base[1] + far * dy)
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))]
        xs, ys = [a for a, _ in pts], [b for _, b in pts]
        self.centre = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
        mx = (max(xs) - min(xs)) / 2 + 0.25
        my = (max(ys) - min(ys)) / 2 + 0.3
        # use the whole canvas, wide or tall
        self.set_view(max(mx * self.size / self.w, my * self.size / self.h))

    def draw(self, lay, course=None, laid=(), message=None, centre=None, asked=(),
             taken=(), start=None):
        """course None = all courses; laid = slot indexes already in place;
        asked = layout.footprint() of where the user put it (drawn as outlines,
        red for pieces out of reach) when it was moved into reach."""
        c = self.c
        c.delete('all')
        self.items = {}
        self.draw_site()
        for x, y, _z, yaw, length, ok in asked:
            self.rect(x, y, yaw, length, layout.BRICK_WIDTH, fill='',
                      outline='#999999' if ok else '#e00000', width=1 if ok else 2,
                      dash=(4, 2))
        self.draw_stations(lay)
        if lay is None:
            if centre:
                x, y = centre
                c.create_line(*self.px(x - 0.08, y), *self.px(x + 0.08, y), fill='red', width=3)
                c.create_line(*self.px(x, y - 0.08), *self.px(x, y + 0.08), fill='red', width=3)
            if message:
                c.create_text(10, 10, text=message, anchor='nw', fill='#c00000',
                              width=self.size - 20)
            return
        pitch = lay.supply_spacing
        for z in lay.zones:                     # supply areas, rows x columns
            xs = [p[0] for p in z.cells]
            ys = [p[1] for p in z.cells]
            c.create_rectangle(*self.px(min(xs) - pitch / 2, max(ys) + pitch / 2),
                               *self.px(max(xs) + pitch / 2, min(ys) - pitch / 2),
                               fill=ZONE_FILL[z.name], outline=ZONE_EDGE[z.name], width=2)
            for cx, cy in z.cells:
                c.create_rectangle(*self.px(cx - pitch / 2, cy + pitch / 2),
                                   *self.px(cx + pitch / 2, cy - pitch / 2),
                                   outline=ZONE_EDGE[z.name], dash=(2, 3))
            label = 'FULL bricks' if z.name == 'full' else 'HALF / cut pieces'
            c.create_text(*self.px(min(xs) - pitch / 2, max(ys) + pitch / 2),
                          text=f'{label}: {z.rows} x {z.columns}', anchor='sw',
                          fill=ZONE_EDGE[z.name], font=('TkDefaultFont', 9, 'bold'))
        for i, p in enumerate(lay.pallets, start=1):      # pallets of stacked bricks
            self.rect(p.x, p.y, p.yaw, layout.PALLET_LENGTH, layout.PALLET_WIDTH,
                      fill=PALLET_FILL, outline=PALLET_EDGE, width=2)
            if self.detail():
                label = 'pallet' if p.name == 'full' else 'halves'
                c.create_text(*self.px(p.x, max(q[1] for q in p.corners()) + 0.02),
                              text=f'{label} {i}: {len(p.bricks)}', anchor='s',
                              fill=PALLET_EDGE, font=('TkDefaultFont', 8, 'bold'))
        if lay.pile_centre:                                # heap on the ground
            # The stock (lower layers, not used) under the bricks in use.
            for x, y, _z, yaw, length in sorted(lay.stock, key=lambda b: b[2]):
                self.rect(x, y, yaw, length, layout.BRICK_WIDTH, fill=STOCK_FILL,
                          outline=STOCK_EDGE)
            # Label on the side of the heap away from the structure.
            ys = [q[1] for q in lay.supply] + [b[1] for b in lay.stock]
            above = lay.pile_centre[1] > lay.wall_y
            c.create_text(*self.px(lay.pile_centre[0], max(ys) + 0.12 if above
                                   else min(ys) - 0.12),
                          text=f'HEAP: {lay.supply_count} in use + {len(lay.stock)} stock, '
                               f'{lay.heap_layers} layers',
                          anchor='s' if above else 'n',
                          fill=PALLET_EDGE, font=('TkDefaultFont', 9, 'bold'))
        for x, y, yaw, length, top, waiting, deepest in stack_tops(lay, taken):
            n = top if top is not None else deepest
            kind = layout.piece_kind(length)
            item = self.rect(x, y, yaw, length, layout.BRICK_WIDTH,
                             fill='' if top is None else PIECE_COLOURS[kind], outline='#333',
                             dash=(2, 2) if top is None else ())
            self.items[item] = ('supply', n)
            if self.detail() and top is not None and lay.pile_centre == ():
                c.create_text(*self.px(x, y), text=str(top), font=('TkDefaultFont', 7))
        order = sorted(range(lay.count), key=lambda i: lay.slots[i].course)
        for i in order:
            s = lay.slots[i]
            kind = layout.piece_kind(s.length)
            shown = course is None or s.course == course
            if course is not None and s.course > course:
                continue
            item = self.rect(
                s.x, s.y, s.yaw, s.length, layout.BRICK_WIDTH,
                fill=PIECE_COLOURS[kind] if shown else '#eeeeee',
                outline='#1d7a32' if i in laid else ('#222' if shown else '#bbbbbb'),
                width=3 if i in laid else 1,
                stipple='' if shown and (course is not None or s.course == lay.rows - 1)
                else 'gray50')
            self.items[item] = ('slot', i)
            if shown and course is not None:
                hl = s.length * 0.32
                dx, dy = hl * math.cos(s.yaw), hl * math.sin(s.yaw)
                c.create_line(*self.px(s.x - dx, s.y - dy), *self.px(s.x + dx, s.y + dy),
                              fill='#ffffff', width=1)
                c.create_text(*self.px(s.x, s.y), text=str(i + 1),
                              font=('TkDefaultFont', 8, 'bold'))
        if start is not None and 0 <= start < lay.count:     # version 12: the chosen start
            s = lay.slots[start]
            self.rect(s.x, s.y, s.yaw, s.length, layout.BRICK_WIDTH, fill='',
                      outline=START_COLOUR, width=4)
            c.create_text(*self.px(s.x, s.y + 0.13), text='START', fill=START_COLOUR,
                          font=('TkDefaultFont', 9, 'bold'))
        if lay.shape == 'custom':
            if message:
                c.create_text(10, 10, text=message, anchor='nw', fill='#b35c00',
                              width=self.size - 20)
            return
        x, y = lay.wall_x, lay.wall_y
        c.create_oval(*self.px(x - 0.03, y + 0.03), *self.px(x + 0.03, y - 0.03),
                      outline='red', width=2)
        if lay.shape != 'circle':
            c.create_line(*self.px(x, y), *self.px(x + 0.25 * math.cos(lay.wall_yaw),
                                                   y + 0.25 * math.sin(lay.wall_yaw)),
                          fill='red', width=2, arrow='last')
        if message:
            c.create_text(10, 10, text=message, anchor='nw', fill='#b35c00',
                          width=self.size - 20)

    def draw_handles(self, found):
        """The drag handles from handles(): red centre, blue turn dot,
        orange size square."""
        c = self.c
        if 'turn' in found:
            c.create_line(*self.px(*found['move']), *self.px(*found['turn']), fill='#1f4fb0',
                          dash=(3, 2))
            u, v = self.px(*found['turn'])
            c.create_oval(u - 7, v - 7, u + 7, v + 7, fill='#1f4fb0', outline='white', width=2)
        if 'size' in found:
            u, v = self.px(*found['size'])
            c.create_rectangle(u - 7, v - 7, u + 7, v + 7, fill='#e08a1a', outline='white',
                               width=2)
        if 'move' not in found:
            return
        u, v = self.px(*found['move'])
        c.create_oval(u - 6, v - 6, u + 6, v + 6, fill='#d00000', outline='white', width=2)

    def draw_corners(self, pts, closed, editable=True):
        """A custom building's clicked corners: numbered purple dots, the
        wall centre lines between them, and (dashed) the last-to-first wall
        when the outline is closed."""
        c = self.c
        for k in range(len(pts) - 1):
            c.create_line(*self.px(*pts[k]), *self.px(*pts[k + 1]), fill='#7a3db8', width=2)
        if closed and len(pts) > 2:
            c.create_line(*self.px(*pts[-1]), *self.px(*pts[0]), fill='#7a3db8', width=2,
                          dash=(5, 3))
        for k, p in enumerate(pts, start=1):
            u, v = self.px(*p)
            r = 6 if editable else 4
            c.create_oval(u - r, v - r, u + r, v + r, fill='#7a3db8', outline='white', width=2)
            c.create_text(u + 8, v - 8, text=str(k), anchor='sw', fill='#5a1d98',
                          font=('TkDefaultFont', 9, 'bold'))
        if editable and len(pts) < 2:
            c.create_text(self.w / 2, self.h - 14, fill='#5a1d98',
                          font=('TkDefaultFont', 10, 'bold'),
                          text='Click on the map to put down the corners of your building')

    def draw_goal(self, goal):
        """Where the base was sent: a target cross, drawn the moment the key
        or button is pressed."""
        u, v = self.px(*goal)
        c = self.c
        c.create_oval(u - 10, v - 10, u + 10, v + 10, outline='#0a7d8c', width=2, dash=(3, 2))
        c.create_line(u - 14, v, u + 14, v, fill='#0a7d8c', width=2)
        c.create_line(u, v - 14, u, v + 14, fill='#0a7d8c', width=2)
        bu, bv = self.px(*self.base)
        c.create_line(bu, bv, u, v, fill='#0a7d8c', dash=(4, 3), arrow='last')

    def thing_at(self, u, v):
        for item in reversed(self.c.find_overlapping(u - 1, v - 1, u + 1, v + 1)):
            if item in self.items:
                return self.items[item]
        return None


def arm_points(q):
    """(r, z) of the shoulder, elbow, wrist and grip point in the arm's
    vertical plane, for joint angles q (kinematics.forward's chain)."""
    _, a, b, c_, _ = q
    pts = [(0.0, kinematics.BASE_HEIGHT), (0.0, kinematics.SHOULDER_HEIGHT)]
    r, z = pts[-1]
    for length, angle in ((kinematics.UPPER_ARM, a), (kinematics.FOREARM, a + b),
                          (kinematics.WRIST_TO_GRIP, a + b + c_)):
        r, z = r + length * math.sin(angle), z + length * math.cos(angle)
        pts.append((r, z))
    return pts


def dome_outline(step=0.02):
    """The arm's reach (r, z) for the gripper pointing down, as the outer and
    inner edge: [(far, z)], [(near, z)] from the ground up."""
    outer, inner = [], []
    z = 0.0
    while z < 2.4:
        near, far = layout.reach_band(z)
        if far > 0:
            outer.append((far, z))
            inner.append((near, z))
        z = round(z + step, 3)
    return outer, inner


SIDE_VIEWS = ('front (looking along +y)', 'side (looking along -x)')


class SideView:
    """The site seen from the side, on a Tk canvas that can be resized: the
    robot (base, pedestal, arm at home), its reach as a see-through dome, the
    structure course by course, the pallets and the heap, and the robot's
    other positions. `look` picks the direction: SIDE_VIEWS[0] shows x across
    the screen, SIDE_VIEWS[1] shows y."""

    def __init__(self, canvas, width, height):
        self.c = canvas
        self.width, self.height = width, height
        self.look = SIDE_VIEWS[0]
        self.zoom = 1.0
        self.base = (0.0, 0.0)

    def resize(self, width, height):
        self.width, self.height = max(100, int(width)), max(80, int(height))

    def _axis(self, x, y):
        return x if self.look == SIDE_VIEWS[0] else y

    def _frame(self, lay):
        """Horizontal range (lo, hi) in m and the scale (px per m)."""
        hs = [self._axis(*self.base) - 2.6, self._axis(*self.base) + 2.6]
        if lay is not None:
            hs += [self._axis(t.x, t.y) for t in lay.slots]
            hs += [self._axis(*p) for p in lay.supply]
            hs += [self._axis(*p) for p in lay.stations]
        lo, hi = min(hs) - 0.3, max(hs) + 0.3
        mid, half = (lo + hi) / 2, (hi - lo) / 2 / self.zoom
        top = 2.3 / self.zoom
        scale = min(self.width / (2 * half), (self.height - 30) / top)
        return mid, scale

    def px(self, h, z):
        return (self.width / 2 + (h - self.mid) * self.scale, self.height - 22 - z * self.scale)

    def box(self, h0, h1, z0, z1, **kw):
        return self.c.create_rectangle(*self.px(h0, z1), *self.px(h1, z0), **kw)

    def draw(self, lay, laid=(), course=None):
        c = self.c
        c.delete('all')
        self.mid, self.scale = self._frame(lay)
        ground = self.px(0, 0)[1]
        c.create_rectangle(0, ground, self.width, self.height, fill='#d9cdb8', outline='')
        c.create_line(0, ground, self.width, ground, fill='#7a6a50', width=2)
        for i in range(-20, 21):                      # 0.5 m ticks on the ground
            h = i / 2
            u, _ = self.px(h, 0)
            if 0 <= u <= self.width:
                c.create_line(u, ground, u, ground + 4, fill='#7a6a50')
                if i % 2 == 0:
                    c.create_text(u, ground + 6, text=f'{h:g}', anchor='n', fill='#6a5a40',
                                  font=('TkDefaultFont', 7))
        for z in (0.5, 1.0, 1.5, 2.0):                # height marks on the left
            _, v = self.px(0, z)
            c.create_line(0, v, 8, v, fill='#999')
            c.create_text(10, v, text=f'{z:g} m', anchor='w', fill='#999',
                          font=('TkDefaultFont', 7))
        self._dome()
        if lay is not None:
            for k, p in enumerate(lay.stations):
                if k and math.dist(p, self.base) > 1e-3:
                    self._robot(self._axis(*p), ghost=True, label=str(k + 1))
            self._supply(lay)
            self._structure(lay, laid, course)
        self._robot(self._axis(*self.base))
        axis = 'x' if self.look == SIDE_VIEWS[0] else 'y'
        c.create_text(self.width - 6, 6, anchor='ne', fill='#333',
                      text=f'Side view, {self.look}: {axis} across, height up', font=(
                          'TkDefaultFont', 8, 'bold'))
        b = layout.BRICK
        c.create_text(self.width - 6, 20, anchor='ne', fill='#555',
                      text=f'brick {b.length * 1000:g} x {b.width * 1000:g} x '
                           f'{b.height * 1000:g} mm, {b.mass:.2f} kg; course '
                           f'{b.height * 1000:g} mm (dry stacked)',
                      font=('TkDefaultFont', 8))

    def _dome(self):
        """The arm's reach above the ground (gripper pointing down), drawn
        see-through over everything round the base."""
        outer, inner = dome_outline()
        if not outer:
            return
        h0 = self._axis(*self.base)
        for side in (1, -1):
            ring = [(h0 + side * r, z) for r, z in outer] + \
                   [(h0 + side * r, z) for r, z in reversed(inner)]
            pts = []
            for h, z in ring:
                pts += self.px(h, z)
            self.c.create_polygon(pts, fill=DOME_FILL, outline=DOME_EDGE, stipple='gray25',
                                  width=1, smooth=False)
        far, z = max(outer)
        self.c.create_text(*self.px(h0 - far + 0.05, z + 0.25), anchor='w',
                           text='reach (see-through dome)', fill=DOME_EDGE,
                           font=('TkDefaultFont', 8))

    def _robot(self, h, ghost=False, label=''):
        c = self.c
        colour = STATION_COLOUR if ghost else '#333'
        dash = (4, 2) if ghost else ()
        # version 12: a track (belt round sprocket and idler, two road
        # wheels), the deck over it, the pedestal
        r = (tracks.END_RADIUS + tracks.BELT) * self.scale
        for end in (-tracks.CENTRES / 2, tracks.CENTRES / 2):
            u, v = self.px(h + end, tracks.END_Z)
            c.create_oval(u - r, v - r, u + r, v + r, fill='' if ghost else '#1a1a1a',
                          outline=colour, dash=dash)
        self.box(h - tracks.CENTRES / 2, h + tracks.CENTRES / 2, 0.0, tracks.TOP,
                 fill='' if ghost else '#1a1a1a', outline='' if not ghost else colour, dash=dash)
        if not ghost:
            for w in tracks.WHEELS[:4]:
                u, v = self.px(h + w.x, w.z)
                rr = (w.radius - 0.01) * self.scale
                c.create_oval(u - rr, v - rr, u + rr, v + rr, fill='#9a9a9a', outline='#555')
        self.box(h - 0.30, h + 0.30, tracks.TOP, tracks.TOP + 0.035,
                 fill='' if ghost else '#e0b020', outline=colour, dash=dash)
        self.box(h - 0.12, h + 0.12, tracks.TOP + 0.035, kinematics.BASE_HEIGHT,
                 fill='' if ghost else '#888', outline=colour, dash=dash)
        if ghost:
            c.create_text(*self.px(h, 0.35), text=label, fill=colour,
                          font=('TkDefaultFont', 9, 'bold'))
            return
        q = kinematics.inverse(*layout.HOME)
        pts = arm_points(q)
        heading = q[0]
        k = math.cos(heading) if self.look == SIDE_VIEWS[0] else math.sin(heading)
        line = []
        for r, z in pts:
            line += self.px(h + r * k, z)
        c.create_line(line, fill='#f07b00', width=max(3, int(0.08 * self.scale)),
                      capstyle='round', joinstyle='round')
        for r, z in pts[1:-1]:
            u, v = self.px(h + r * k, z)
            c.create_oval(u - 4, v - 4, u + 4, v + 4, fill='#333', outline='')
        c.create_text(*self.px(h, kinematics.BASE_HEIGHT / 2), text='robot', fill='white',
                      font=('TkDefaultFont', 7))

    def _extent(self, x, y, yaw, length, width):
        """(centre, half width) of a brick footprint seen from this side."""
        if self.look == SIDE_VIEWS[0]:
            e = abs(math.cos(yaw)) * length / 2 + abs(math.sin(yaw)) * width / 2
            return x, e
        e = abs(math.sin(yaw)) * length / 2 + abs(math.cos(yaw)) * width / 2
        return y, e

    def _depth(self, x, y):
        """Distance into the screen (bigger = further away, drawn first)."""
        return y if self.look == SIDE_VIEWS[0] else -x

    def _supply(self, lay):
        for p in lay.pallets:
            h, e = self._extent(p.x, p.y, p.yaw, layout.PALLET_LENGTH, layout.PALLET_WIDTH)
            self.box(h - e, h + e, 0.0, layout.PALLET_HEIGHT, fill=PALLET_FILL,
                     outline=PALLET_EDGE)
        bricks = [(x, y, z, yaw, length, STOCK_FILL) for x, y, z, yaw, length in lay.stock]
        bricks += [(*lay.supply_pose(n)[:3], lay.supply_heading(n), lay.piece_length(n),
                    '#c98a70') for n in range(lay.count + 1, lay.supply_count + 1)]
        bricks += [(*lay.supply_pose(n)[:3], lay.supply_heading(n), lay.piece_length(n),
                    PIECE_COLOURS[layout.piece_kind(lay.piece_length(n))])
                   for n in range(1, lay.count + 1)]
        hh = layout.BRICK_HEIGHT / 2
        for x, y, z, yaw, length, fill in sorted(bricks, key=lambda b: -self._depth(b[0], b[1])):
            h, e = self._extent(x, y, yaw, length, layout.BRICK_WIDTH)
            self.box(h - e, h + e, z - hh, z + hh, fill=fill, outline='#6b4a3a')

    def _structure(self, lay, laid, course):
        hh = layout.BRICK_HEIGHT / 2

        def key(i):
            t = lay.slots[i]
            return t.course, -self._depth(t.x, t.y)
        order = sorted(range(lay.count), key=key)
        for i in order:
            s = lay.slots[i]
            if course is not None and s.course > course:
                continue
            h, e = self._extent(s.x, s.y, s.yaw, s.length, layout.BRICK_WIDTH)
            kind = layout.piece_kind(s.length)
            done = i in laid
            self.box(h - e, h + e, s.z - hh, s.z + hh,
                     fill=PIECE_COLOURS[kind],
                     stipple='' if done or not laid else 'gray50',
                     outline='#1d7a32' if done else '#3a2a20', width=2 if done else 1)


class IsoView:
    """The site in 3D (a turnable bird's-eye view) on a Tk canvas: the
    ground, the robot with its arm, the pallets or the heap with the bricks
    still waiting, and the structure. While it is being built, the pieces
    already laid are solid and the rest are shown as a see-through outline,
    so you watch the house go up. Drag to turn it, the wheel to zoom."""

    def __init__(self, canvas, width, height):
        self.c = canvas
        self.width, self.height = width, height
        self.azimuth = -30.0           # degrees: looking from the front left
        self.elevation = 35.0          # degrees above the ground
        self.zoom = 1.0
        self.base = (0.0, 0.0)
        self.heading = 0.0             # the chassis's heading (rad)

    def resize(self, width, height):
        self.width, self.height = max(100, int(width)), max(80, int(height))

    def turn(self, degrees, tilt=0.0):
        self.azimuth = (self.azimuth + degrees + 180) % 360 - 180
        self.elevation = min(80.0, max(10.0, self.elevation + tilt))

    # projection: world (x, y, z) -> screen, unscaled, and the depth
    def _setup(self):
        a, e = math.radians(self.azimuth), math.radians(self.elevation)
        self._ca, self._sa = math.cos(a), math.sin(a)
        self._ce, self._se = math.cos(e), math.sin(e)
        # unit vector on the ground pointing towards the viewer
        self.toward = (self._sa, -self._ca)

    def _uv(self, x, y, z):
        xr = x * self._ca + y * self._sa
        yr = -x * self._sa + y * self._ca
        return xr, -(yr * self._se + z * self._ce)

    def depth(self, x, y, z):
        """Bigger = further from the viewer (drawn first)."""
        yr = -x * self._sa + y * self._ca
        return yr * self._ce - z * self._se

    def px(self, x, y, z):
        u, v = self._uv(x, y, z)
        return self.ox + u * self.scale, self.oy + v * self.scale

    def _fit(self, pts):
        uv = [self._uv(*p) for p in pts]
        us, vs = [p[0] for p in uv], [p[1] for p in uv]
        du, dv = max(max(us) - min(us), 0.5), max(max(vs) - min(vs), 0.5)
        self.scale = min((self.width - 40) / du, (self.height - 50) / dv) * self.zoom
        self.ox = self.width / 2 - (max(us) + min(us)) / 2 * self.scale
        self.oy = (self.height + 10) / 2 - (max(vs) + min(vs)) / 2 * self.scale

    # -- boxes
    def _box_faces(self, x, y, yaw, length, width, z0, z1):
        """Visible faces of a box as [(points, shade)]: shade 0 = top, 1/2 = sides."""
        foot = layout.rect_corners(x, y, yaw, length, width)
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(foot, foot[1:] + foot[:1]))
        if area < 0:
            foot = foot[::-1]
        faces = []
        tx, ty = self.toward
        for a, b in zip(foot, foot[1:] + foot[:1]):
            nx, ny = b[1] - a[1], -(b[0] - a[0])           # outward normal
            dot = nx * tx + ny * ty
            if dot > 1e-9:
                shade = 1 if abs(nx) * abs(self._sa) + abs(ny) * abs(self._ca) > \
                    0.7 * math.hypot(nx, ny) else 2
                faces.append(([a + (z0,), b + (z0,), b + (z1,), a + (z1,)], shade))
        faces.append(([p + (z1,) for p in foot], 0))
        return faces

    def _draw_box(self, item):
        x, y, yaw, length, width, z0, z1, colours, style = item
        c = self.c
        for pts, shade in self._box_faces(x, y, yaw, length, width, z0, z1):
            flat = []
            for p in pts:
                flat += self.px(*p)
            if style == 'ghost':
                c.create_polygon(flat, fill='', outline='#c08070', dash=(2, 2))
            else:
                c.create_polygon(flat, fill=colours[shade],
                                 outline=colours[3] if len(colours) > 3 else '#3a2a20',
                                 width=2 if style == 'laid' else 1)

    @staticmethod
    def _shades(fill):
        """(top, side lit, side dark, outline) colours from one fill colour."""
        r, g, b = (int(fill[i:i + 2], 16) for i in (1, 3, 5))

        def mix(f):
            return '#%02x%02x%02x' % tuple(max(0, min(255, int(v * f))) for v in (r, g, b))
        return (mix(1.12), mix(0.88), mix(0.68), mix(0.45))

    def draw(self, lay, laid=(), course=None, running=False):
        c = self.c
        c.delete('all')
        self._setup()
        hh = layout.BRICK_HEIGHT / 2
        bx, by = self.base
        boxes = []
        # robot (v12): two tracks, the deck over them, the pedestal (the arm
        # is drawn last, on top)
        hd = self.heading
        for k in (0, 1):
            wy = tracks.side_y(k)
            boxes.append((bx - wy * math.sin(hd), by + wy * math.cos(hd), hd, tracks.LENGTH,
                          tracks.BELT_WIDTH, 0.0, tracks.TOP, self._shades('#262626'), ''))
        boxes.append((bx, by, hd, 0.60, 0.52, tracks.TOP, tracks.TOP + 0.035,
                      self._shades('#e0b020'), ''))
        boxes.append((bx, by, hd, 0.24, 0.24, tracks.TOP + 0.035, kinematics.BASE_HEIGHT,
                      self._shades('#8a8a8a'), ''))
        pts = [(bx - 1.0, by - 1.0, 0.0), (bx + 1.0, by + 1.0, 0.0),
               (bx, by, kinematics.SHOULDER_HEIGHT + 0.6)]
        if lay is not None:
            for p in lay.pallets:
                boxes.append((p.x, p.y, p.yaw, layout.PALLET_LENGTH, layout.PALLET_WIDTH, 0.0,
                              layout.PALLET_HEIGHT, self._shades(PALLET_FILL), ''))
                pts += [q + (0.0,) for q in p.corners()]
            taken = set(laid_supply(lay, laid)) if running else set()
            for x, y, z, yaw, length in lay.stock:
                boxes.append((x, y, yaw, length, layout.BRICK_WIDTH, z - hh, z + hh,
                              self._shades(STOCK_FILL), ''))
            for n in range(1, lay.supply_count + 1):
                if n in taken:
                    continue
                x, y, z, _ = lay.supply_pose(n)
                length = lay.piece_length(n)
                boxes.append((x, y, lay.supply_heading(n), length, layout.BRICK_WIDTH,
                              z - hh, z + hh,
                              self._shades(PIECE_COLOURS[layout.piece_kind(length)]), ''))
                pts.append((x, y, z))
            for i, s in enumerate(lay.slots):
                if course is not None and s.course > course:
                    continue
                done = i in laid
                style = 'laid' if done else ('ghost' if running else '')
                boxes.append((s.x, s.y, s.yaw, s.length, layout.BRICK_WIDTH, s.z - hh, s.z + hh,
                              self._shades(PIECE_COLOURS[layout.piece_kind(s.length)]), style))
                pts.append((s.x, s.y, s.z + hh))
                pts.append((s.x, s.y, 0.0))
            for k, (x, y) in enumerate(lay.stations):
                pts.append((x, y, 0.0))
        self._fit(pts)
        # the ground: a grid round everything
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x0, x1 = math.floor(min(xs)) - 0.5, math.ceil(max(xs)) + 0.5
        y0, y1 = math.floor(min(ys)) - 0.5, math.ceil(max(ys)) + 0.5
        ground = []
        for p in ((x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)):
            ground += self.px(*p)
        c.create_polygon(ground, fill='#d9d4c7', outline='#b5ad98')
        g = x0
        while g <= x1 + 1e-9:
            c.create_line(*self.px(g, y0, 0), *self.px(g, y1, 0), fill='#c7c0ad')
            g += 0.5
        g = y0
        while g <= y1 + 1e-9:
            c.create_line(*self.px(x0, g, 0), *self.px(x1, g, 0), fill='#c7c0ad')
            g += 0.5
        if lay is not None:                 # the robot's later positions, on the ground
            for k, (x, y) in enumerate(lay.stations):
                if k and math.dist((x, y), self.base) > 1e-3:
                    ring = []
                    for q in layout.rect_corners(x, y, 0.0, 0.62, 0.46):
                        ring += self.px(q[0], q[1], 0.0)
                    c.create_polygon(ring, fill='', outline=STATION_COLOUR, dash=(4, 2),
                                     width=2)
                    c.create_text(*self.px(x, y, 0.0), text=str(k + 1), fill=STATION_COLOUR,
                                  font=('TkDefaultFont', 10, 'bold'))
        for item in sorted(boxes, key=lambda b: (-self.depth(b[0], b[1], b[5]))):
            self._draw_box(item)
        # the arm at home, on top; it stands on the chassis, so it turns
        # with it (version 12)
        q = kinematics.inverse(*layout.HOME)
        line = []
        a = q[0] + hd
        for r, z in arm_points(q):
            line += self.px(bx + r * math.cos(a), by + r * math.sin(a), z)
        c.create_line(line, fill='#f07b00', width=max(3, int(0.06 * self.scale)),
                      capstyle='round', joinstyle='round')
        done = len([i for i in laid if i < (lay.count if lay else 0)])
        title = '3D view: drag to turn, mouse wheel to zoom'
        if lay is not None and running:
            title += f'   |   {done} of {lay.count} laid (outline = still to lay)'
        c.create_text(8, 6, anchor='nw', text=title, fill='#333',
                      font=('TkDefaultFont', 9, 'bold'))


def laid_supply(lay, laid):
    """The supply bricks used for the laid slots (brick n is laid in slot n - 1)."""
    return [i + 1 for i in laid]


class ScrollFrame:
    """A panel that scrolls up and down when its content is taller than the
    space it has (small screens), so nothing is ever cut off."""

    def __init__(self, parent, tk, ttk, padding=(8, 6)):
        self.canvas = tk.Canvas(parent, highlightthickness=0, borderwidth=0)
        self.bar = ttk.Scrollbar(parent, orient='vertical', command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, padding=padding)
        self.window = self.canvas.create_window(0, 0, window=self.inner, anchor='nw')
        self.canvas.configure(yscrollcommand=self.bar.set)
        self.inner.bind('<Configure>', self._changed)
        self.canvas.bind('<Configure>', self._changed)
        self.bar.pack(side='right', fill='y')
        self.canvas.pack(side='left', fill='both', expand=True)

    def _changed(self, _event=None):
        self.canvas.itemconfigure(self.window, width=self.canvas.winfo_width())
        self.canvas.configure(scrollregion=(0, 0, self.inner.winfo_reqwidth(),
                                            self.inner.winfo_reqheight()))

    def scroll(self, units):
        if self.inner.winfo_reqheight() > self.canvas.winfo_height():
            self.canvas.yview_scroll(units, 'units')


VIEW_MODES = ('3D view',) + SIDE_VIEWS
HELP_HEIGHT = 86          # px: the explanation box keeps this height whatever it says
HELP_BG = '#eef3fb'
# Version 11: hold a key (or a button) to drive; let go and it stops.
HEARTBEAT_MS = 100        # ms: the held word is sent this often (drive.HOLD_TIMEOUT 0.4 s)
RELEASE_MS = 60           # ms: a key let go and pressed again this soon is still held
CONTROL_KEYS = ('Hold a key to drive the tracks, let go to stop:\n'
                'W or Up      forward (both tracks)\n'
                'S or Down    back (reverse)\n'
                'A or Left    turn left on the spot\n'
                'D or Right   turn right on the spot\n'
                'W+A / W+D    curve left / right\n'
                '+ / -        faster / slower (E / Q)\n'
                'B or Enter   build from here\n'
                'N  drive to the next position\n'
                'R  the tray is loaded (bricks on the robot)')
DRIVE_KEYS = {'w': 'forward', 'up': 'forward', 's': 'back', 'down': 'back',
              'a': 'left', 'left': 'left', 'd': 'right', 'right': 'right'}
BUILD_KEYS = ('b', 'return', 'kp_enter')
SPEED_KEYS = {'plus': 'faster', 'equal': 'faster', 'kp_add': 'faster', 'e': 'faster',
              'minus': 'slower', 'kp_subtract': 'slower', 'q': 'slower'}
TYPING = ('Entry', 'TEntry', 'Spinbox', 'TSpinbox', 'Text', 'TCombobox', 'Listbox')


# ---- the window ------------------------------------------------------------

class App:
    def __init__(self, root, map_size=None):
        import tkinter as tk
        from tkinter import ttk
        self.tk, self.ttk = tk, ttk
        self.root = root
        root.title('Brick-laying robot - plan and build')
        self.vars = {}
        self.rows_widgets = {}
        self.proc = None
        self.lines = queue.Queue()
        self.lay = None
        self.fitted = None            # layout that fits, when lay is out of reach
        self.laid = set()
        self.taken = set()          # supply bricks picked up
        self.final = None          # ('FINISHED' / 'STOPPED', text) of the last run
        self.stopping = False      # Stop pressed: the shutdown messages are not faults
        self._estimates = {}          # id(layout) -> [layout, time at real speed (s)], 10.3
        self._estimate_key = None
        self.mover = None             # move_base serve:=true: sends moves at once (10.3)
        self.goal = None              # where the base was last sent, until it gets there
        self._key_time = {}           # last time each move key was taken (no key-repeat run)
        self.held = {}                # version 11: drive keys / buttons held -> drive word
        self._sent_speed = None       # version 12: the drive speed the robot was sent
        self._release = {}            # their let-go timers (key repeat filter)
        self._beat = None             # the heartbeat timer while something is held
        self._pending = None
        self._resize_job = None
        self._view_job = None
        self.drag = None              # (handle, grab offset) while the mouse drags
        self.view_drag = None         # last pointer position while turning the 3D view
        self._last_shape = None
        self.planner = Planner()
        self.checking = False         # a check is running in the background
        self.build_when_ready = False  # Build pressed while the inputs were being checked
        self.base = (0.0, 0.0)        # where the robot's base is (from the running task)
        self.heading = 0.0            # which way its chassis faces (rad)
        self.move_ask = None          # (text, (x, y), position no.) while it waits to be moved
        self.tray_ask = None          # version 13: text while it waits for the tray to be loaded
        self.upload = None            # version 13: the uploaded floor plan (floor_plan.FloorPlan)
        self._fit_next = True         # zoom the map to the next plan (new shape or plan)

        # The window fits the screen it opens on, whatever its size.
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        width, height = min(1500, sw - 40), min(940, sh - 80)
        root.geometry(f'{width}x{height}+{max(0, (sw - width) // 2)}+{max(0, (sh - height) // 4)}')
        root.minsize(min(900, sw - 20), min(560, sh - 60))
        style = ttk.Style(root)
        if 'clam' in style.theme_names():
            style.theme_use('clam')
        bg = style.lookup('TFrame', 'background') or '#dcdad5'
        root.configure(bg=bg)
        style.configure('Head.TLabel', font=('TkDefaultFont', 11, 'bold'))
        style.configure('Hint.TLabel', foreground='#555555')
        style.configure('Build.TButton', font=('TkDefaultFont', 11, 'bold'), padding=(8, 6))
        style.configure('Section.TLabel', font=('TkDefaultFont', 12, 'bold'),
                        foreground='#1f3f73')
        style.configure('Pad.TButton', padding=(1, 1))
        style.configure('Key.TLabel', font=('TkFixedFont', 8), foreground='#333333')

        panes = ttk.PanedWindow(root, orient='horizontal')
        panes.pack(fill='both', expand=True)
        left = ttk.Frame(panes, width=390)
        right = ttk.Frame(panes)
        panes.add(left, weight=0)
        panes.add(right, weight=1)
        # Version 10.3: one panel, top to bottom: the explanation (fixed
        # space), what to build and the build settings (scrolls), then the
        # robot controls and Build / Stop (always in view).
        self._build_help(left)
        self._build_actions(left)
        self._build_controls(left)
        holder = ttk.Frame(left)
        holder.pack(fill='both', expand=True, padx=(4, 0))
        panel = ScrollFrame(holder, tk, ttk)
        self.scrollers = (panel,)
        self._build_design(panel.inner)
        self._build_settings(panel.inner)
        self._build_views(right, map_size)

        root.bind_all('<MouseWheel>', self._wheel, add='+')
        root.bind_all('<Button-4>', self._wheel, add='+')
        root.bind_all('<Button-5>', self._wheel, add='+')
        root.bind('[', lambda e: self.turn(15))
        root.bind(']', lambda e: self.turn(-15))
        root.bind('<Control-Return>', lambda e: self.build())
        # The robot controls: W A S D or the arrow keys, N = next position.
        root.bind_all('<KeyPress>', self._key, add='+')
        root.bind_all('<KeyRelease>', self._key_up, add='+')
        root.bind('<Escape>', lambda e: self.map.c.focus_set())
        root.protocol('WM_DELETE_WINDOW', self.quit)
        self._show_alert()               # the controls start off until a build runs
        self.refresh()
        self.root.after(200, self._poll)
        self.root.after(40, self._poll_check)

    # -- building the window
    def _build_actions(self, parent):
        """Always visible at the bottom left: the check result and Build / Stop."""
        tk, ttk = self.tk, self.ttk
        box = ttk.Frame(parent, padding=(8, 6, 4, 8))
        box.pack(side='bottom', fill='x')
        ttk.Separator(box).pack(fill='x', pady=(0, 6))
        self.status = tk.Label(box, text='', font=('TkDefaultFont', 13, 'bold'), fg='white',
                               bg='#777', padx=6, pady=5)
        self.status.pack(fill='x')
        self.status_text = ttk.Label(box, text='', wraplength=360, justify='left')
        self.status_text.pack(fill='x', pady=(3, 3))
        self.estimate_text = ttk.Label(box, text='', foreground='#1f3f73')
        self.estimate_text.pack(fill='x')
        self.fit_btn = ttk.Button(box, text='Move into reach', command=self.move_into_reach)
        self.fit_btn.pack(fill='x')
        buttons = ttk.Frame(box)
        buttons.pack(fill='x', pady=(6, 0))
        self.build_btn = ttk.Button(buttons, text='Build in Gazebo', style='Build.TButton',
                                    command=self.build)
        self.build_btn.pack(side='left', fill='x', expand=True)
        self.stop_btn = ttk.Button(buttons, text='Stop', style='Build.TButton',
                                   command=self.stop)
        self.stop_btn.pack(side='left', padx=(6, 0))
        self.progress = ttk.Progressbar(box, mode='determinate')
        self.progress.pack(fill='x', pady=(6, 0))
        self.run_text = ttk.Label(box, text='not running', wraplength=360, justify='left',
                                  style='Hint.TLabel')
        self.run_text.pack(fill='x')
        self.alert = tk.Label(box, text='', fg='white', bg=self.root.cget('bg'),
                              wraplength=360, justify='left', font=('TkDefaultFont', 10, 'bold'))
        self.alert.pack(fill='x', pady=(4, 0))
        self.next_btn = ttk.Button(box, text='Move to the next position', command=self.move_next)
        self.next_btn.pack(fill='x')
        self.next_btn.pack_forget()
        box.bind('<Configure>', lambda e: [w.config(wraplength=max(200, e.width - 20))
                                           for w in (self.status_text, self.run_text,
                                                     self.alert)])

    def _head(self, parent, text, row, pad=0):
        self.ttk.Label(parent, text=text, style='Head.TLabel').grid(
            row=row, column=0, columnspan=2, sticky='w', pady=(pad, 0))

    def _field(self, parent, row, key, label, kind, default):
        tk, ttk = self.tk, self.ttk
        var = tk.StringVar(value=str(default))
        lab = ttk.Label(parent, text=label)
        if kind == 'check':           # one tick box across the row
            widget = lab = ttk.Checkbutton(parent, text=label, variable=var, onvalue='true',
                                           offvalue='false')
            lab.grid(row=row, column=0, columnspan=2, sticky='w', pady=2)
        elif kind == 'choice':
            widget = ttk.Combobox(parent, textvariable=var, values=CHOICES[key],
                                  state='readonly', width=12)
        elif kind == 'text':
            widget = ttk.Entry(parent, textvariable=var, width=TEXT_WIDTH.get(key, 14))
        else:
            widget = ttk.Spinbox(parent, textvariable=var, width=12, **self._spin_range(key))
        if kind != 'check':
            lab.grid(row=row, column=0, sticky='w', pady=2)
            widget.grid(row=row, column=1, sticky='we', pady=2)
        var.trace_add('write', lambda *_: self.schedule())
        for w in (lab, widget):
            w.bind('<Enter>', lambda _e, k=key: self._show_help(k))
            w.bind('<Leave>', lambda _e: self._show_help(None))
        widget.bind('<FocusIn>', lambda _e, k=key: self._show_help(k), add='+')
        self.vars[key] = var
        self.rows_widgets[key] = (lab, widget)

    def _build_help(self, parent):
        """The explanation, at the top in a box of fixed height: what the
        shape is, or what the field under the mouse means. It never pushes
        the rest of the panel up or down."""
        tk = self.tk
        box = tk.Frame(parent, height=HELP_HEIGHT, bg=HELP_BG, highlightthickness=1,
                       highlightbackground='#9fb4d6')
        box.pack(side='top', fill='x', padx=(6, 2), pady=(6, 2))
        box.pack_propagate(False)
        self.shape_help = tk.Label(box, text='', bg=HELP_BG, fg='#223355', justify='left',
                                   anchor='nw', wraplength=360, font=('TkDefaultFont', 9),
                                   padx=6, pady=4)
        self.shape_help.pack(fill='both', expand=True)
        box.bind('<Configure>', lambda e: self.shape_help.config(
            wraplength=max(200, e.width - 16)))

    def _build_design(self, f):
        ttk = self.ttk
        f.columnconfigure(1, weight=1)
        ttk.Label(f, text='1. What to build', style='Section.TLabel').grid(
            row=0, column=0, columnspan=2, sticky='w')
        ttk.Label(f, text=f'one standard brick, {layout.BRICK_LENGTH * 1000:.0f} x '
                          f'{layout.BRICK_WIDTH * 1000:.1f} x {layout.BRICK_HEIGHT * 1000:.0f} mm',
                  style='Hint.TLabel').grid(row=1, column=0, columnspan=2, sticky='w')
        sizes = ttk.Frame(f)
        sizes.grid(row=2, column=0, columnspan=2, sticky='we', pady=(4, 0))
        sizes.columnconfigure(1, weight=1)
        self.custom_only = []
        r = 0
        for key, label, kind, default, _ in FIELDS:
            self._field(sizes, r, key, label, kind, default)
            r += 1
            if key == 'closed':
                r = self._build_corner_tools(sizes, r)
        ttk.Button(f, text='Reset inputs', command=self.reset).grid(
            row=3, column=0, columnspan=2, sticky='we', pady=(8, 0))

    def _build_corner_tools(self, f, r):
        """Custom shape: the buttons for the clicked corners and a line
        saying how many there are and what is missing."""
        ttk = self.ttk
        tools = ttk.Frame(f)
        tools.grid(row=r, column=0, columnspan=2, sticky='we', pady=(2, 2))
        for text, cmd in (('Undo corner', self.undo_corner), ('Clear corners', self.clear_corners),
                          ('Example house', self.example_corners)):
            ttk.Button(tools, text=text, command=cmd).pack(side='left', padx=(0, 3))
        # Version 13: a picture of a floor plan -> the corners and doorways.
        self.upload_btn = ttk.Button(f, text='Upload floor plan (picture)...',
                                     command=self.upload_plan)
        self.upload_btn.grid(row=r + 1, column=0, columnspan=2, sticky='we', pady=(0, 2))
        self.corner_msg = ttk.Label(f, text='', wraplength=340, justify='left',
                                    foreground='#6a2d9e')
        self.corner_msg.grid(row=r + 2, column=0, columnspan=2, sticky='we', pady=(0, 4))
        self.custom_only += [tools, self.upload_btn, self.corner_msg]
        return r + 3

    def _build_settings(self, f):
        tk, ttk = self.tk, self.ttk
        row = 10
        ttk.Separator(f).grid(row=row, column=0, columnspan=2, sticky='we', pady=(12, 6))
        ttk.Label(f, text='2. Build settings', style='Section.TLabel').grid(
            row=row + 1, column=0, columnspan=2, sticky='w')
        # Version 10.3: a speed choice; the numbers below follow it.
        ttk.Label(f, text='Robot speed').grid(row=row + 2, column=0, sticky='w', pady=(4, 0))
        self.speed_choice = tk.StringVar(value=SPEED_LABELS[DEFAULT_SPEED])
        box = ttk.Combobox(f, textvariable=self.speed_choice, state='readonly', width=30,
                           values=list(SPEED_LABELS.values()) + [OWN_SPEEDS])
        box.grid(row=row + 2, column=1, sticky='we', pady=(4, 0))
        for w in (box,):
            w.bind('<Enter>', lambda _e: self._show_help('speed'))
            w.bind('<Leave>', lambda _e: self._show_help(None))
        speed_box = ttk.Frame(f)
        speed_box.grid(row=row + 3, column=0, columnspan=2, sticky='w', pady=(2, 6))
        self.speed_vars = {}
        start = route.PRESETS[DEFAULT_SPEED]
        for col, (key, label, now, top, low, inc) in enumerate((
                ('joint', 'Joints rpm', start.joint_rpm, route.MAX_JOINT_RPM,
                 route.MIN_JOINT_RPM, 0.5),
                ('linear', 'Lines mm/s', start.linear_mm_s, route.MAX_LINEAR_MM_S,
                 route.MIN_LINEAR_MM_S, 50),
                ('base', 'Base mm/s', start.base_mm_s, route.MAX_BASE_MM_S,
                 route.MIN_LINEAR_MM_S, 10))):
            var = tk.StringVar(value=f'{now:g}')
            ttk.Label(speed_box, text=label).grid(row=0, column=col, sticky='w')
            ttk.Spinbox(speed_box, textvariable=var, from_=low, to=top, increment=inc,
                        width=7).grid(row=1, column=col, sticky='w', padx=(0, 6))
            self.speed_vars[key] = var
            var.trace_add('write', lambda *_: self._speed_typed())
        self.speed_choice.trace_add('write', lambda *_: self._speed_chosen())
        self.fast_sim = tk.BooleanVar(value=True)
        checks = (('fast_sim', self.fast_sim,
                   'Fast simulation (Gazebo as fast as this PC can)'),)
        self.gui = tk.BooleanVar(value=True)
        self.auto_move = tk.BooleanVar(value=False)
        self.rotated = tk.BooleanVar(value=False)
        checks += (('gui', self.gui, 'Show the Gazebo window'),
                   ('auto_move', self.auto_move,
                    'Drive to the next position by itself'),
                   ('rotated', self.rotated, 'Test: supply bricks turned 75 deg'))
        r = row + 4
        for key, var, text in checks:
            cb = ttk.Checkbutton(f, text=text, variable=var)
            cb.grid(row=r, column=0, columnspan=2, sticky='w')
            if key in FIELD_HELP:
                cb.bind('<Enter>', lambda _e, k=key: self._show_help(k))
                cb.bind('<Leave>', lambda _e: self._show_help(None))
            r += 1
        # Version 12: where to start building
        ttk.Label(f, text='Start building from').grid(row=r, column=0, sticky='w', pady=(4, 0))
        starts = ttk.Frame(f)
        starts.grid(row=r, column=1, sticky='w', pady=(4, 0))
        self.start_mode = tk.StringVar(value='auto')
        self.start_pick = None
        for value, text in (('auto', 'Auto'), ('manual', 'Manual: click a brick')):
            rb = ttk.Radiobutton(starts, text=text, value=value, variable=self.start_mode,
                                 command=self._start_mode_changed)
            rb.pack(side='left', padx=(0, 8))
            rb.bind('<Enter>', lambda _e: self._show_help('start'))
            rb.bind('<Leave>', lambda _e: self._show_help(None))
        r += 1
        self.start_text = ttk.Label(f, text='the robot chooses which brick to start from',
                                    style='Hint.TLabel', wraplength=320, justify='left')
        self.start_text.grid(row=r, column=0, columnspan=2, sticky='w')
        r += 1
        demo = ttk.Frame(f)
        demo.grid(row=r, column=0, columnspan=2, sticky='w', pady=(2, 0))
        ttk.Label(demo, text='Test: repair demo').pack(side='left')
        self.fault = tk.StringVar(value='')
        ttk.Combobox(demo, textvariable=self.fault, values=('', 'shift', 'drop'),
                     state='readonly', width=8).pack(side='left', padx=6)
        f.bind('<Configure>', lambda e: self.corner_msg.config(
            wraplength=max(200, e.width - 30)), add='+')

    def _build_controls(self, parent):
        """The robot controls, always in view above Build / Stop: a pad of
        buttons and the same moves on the keyboard (W A S D or the arrows)."""
        ttk = self.ttk
        box = ttk.LabelFrame(parent, text=' Robot controls (while it runs) ', padding=(6, 2, 6, 4))
        box.pack(side='bottom', fill='x', padx=(6, 2), pady=(4, 0))
        pad = ttk.Frame(box)
        pad.grid(row=0, column=0, rowspan=2, sticky='nw')
        self.jog_btns = []
        for (r, c), text, word in (((0, 1), 'W forward', 'forward'),
                                   ((1, 0), 'A turn left', 'left'),
                                   ((1, 1), 'B build here', None),
                                   ((1, 2), 'D turn right', 'right'),
                                   ((2, 1), 'S back', 'back'),
                                   ((2, 0), 'N next', None),
                                   ((2, 2), 'R tray loaded', None)):
            if word is None:
                cmd = {'B': self.build_here, 'N': self.move_next,
                       'R': self.tray_loaded}[text[0]]
                b = ttk.Button(pad, text=text, width=11, style='Pad.TButton', command=cmd)
            else:
                # held down: drives while the mouse button is down
                b = ttk.Button(pad, text=text, width=11, style='Pad.TButton')
                b.bind('<ButtonPress-1>', lambda _e, w=word: self.hold(('button', w), w))
                b.bind('<ButtonRelease-1>', lambda _e, w=word: self.let_go(('button', w)))
                b.bind('<Leave>', lambda _e, w=word: self.let_go(('button', w)))
            b.grid(row=r, column=c, padx=1, pady=1)
            self.jog_btns.append(b)
        side = ttk.Frame(box)
        side.grid(row=0, column=1, sticky='nw', padx=(8, 0))
        box.columnconfigure(1, weight=1)
        ttk.Label(side, text=CONTROL_KEYS, style='Key.TLabel', justify='left').pack(anchor='w')
        # Version 12: the driving speed, in real time, changed while it drives
        speed_row = ttk.Frame(box)
        speed_row.grid(row=2, column=0, columnspan=2, sticky='we', pady=(4, 0))
        ttk.Label(speed_row, text='Drive speed').pack(side='left')
        self.drive_speed = self.tk.IntVar(value=int(route.PRESETS[DEFAULT_SPEED].base_mm_s))
        scale = ttk.Scale(speed_row, from_=drive.MIN_DRIVE_MM_S, to=drive.MAX_DRIVE_MM_S,
                          orient='horizontal', length=170,
                          command=lambda _v: self._show_drive_speed())
        scale.configure(variable=self.drive_speed)
        scale.pack(side='left', padx=6)
        scale.bind('<ButtonRelease-1>', lambda _e: self.send_drive_speed())
        self.drive_speed_text = ttk.Label(speed_row, text='', width=26)
        self.drive_speed_text.pack(side='left')
        self._show_drive_speed()
        self.base_text = ttk.Label(box, text='base at (0.00, 0.00)', style='Hint.TLabel',
                                   wraplength=360, justify='left')
        self.base_text.grid(row=3, column=0, columnspan=2, sticky='we', pady=(2, 0))
        box.bind('<Configure>', lambda e: self.base_text.config(
            wraplength=max(200, e.width - 16)))

    def _build_views(self, right, map_size):
        tk, ttk = self.tk, self.ttk
        views = ttk.PanedWindow(right, orient='vertical')
        views.pack(fill='both', expand=True, padx=6, pady=6)
        top_pane = ttk.Frame(views)
        low_pane = ttk.Frame(views)
        views.add(top_pane, weight=3)
        views.add(low_pane, weight=2)

        top = ttk.Frame(top_pane)
        top.pack(fill='x')
        ttk.Label(top, text='Site from above', style='Head.TLabel').pack(side='left')
        for text, cmd in (('Fit', self.zoom_fit), ('+', lambda: self.zoom(1 / ZOOM_STEP)),
                          ('-', lambda: self.zoom(ZOOM_STEP))):
            ttk.Button(top, text=text, width=4, command=cmd).pack(side='right', padx=1)
        ttk.Label(top, text='  Zoom:').pack(side='right')
        self.course = tk.StringVar(value='All courses')
        self.course_box = ttk.Combobox(top, textvariable=self.course, state='readonly',
                                       width=12)
        self.course_box.pack(side='right')
        ttk.Label(top, text='Show:').pack(side='right')
        self.course.trace_add('write', lambda *_: self.redraw())
        size = map_size or 400
        canvas = tk.Canvas(top_pane, width=size, height=size * 0.6, bg='white',
                           highlightthickness=1, highlightbackground='#999')
        canvas.pack(fill='both', expand=True)
        self.map = MapView(canvas, size)
        canvas.bind('<Configure>', self._on_map_size)
        self.legend = tk.Canvas(top_pane, height=22, bg=self.root.cget('bg'),
                                highlightthickness=0)
        self.legend.pack(fill='x')
        self._draw_legend()
        self.hover = ttk.Label(top_pane, text='Drag the structure to move it; hold the mouse '
                                              'over a piece for its details.',
                               style='Hint.TLabel')
        self.hover.pack(anchor='w', fill='x')

        low = ttk.Frame(low_pane)
        low.pack(fill='x', pady=(4, 0))
        self.look = tk.StringVar(value=VIEW_MODES[0])
        for mode in VIEW_MODES:
            ttk.Radiobutton(low, text=mode.split(' (')[0].capitalize() if mode != VIEW_MODES[0]
                            else mode, value=mode, variable=self.look,
                            style='Toolbutton').pack(side='left', padx=(0, 2))
        self.look.trace_add('write', lambda *_: self._draw_side())
        for text, f_ in (('-', 1 / ZOOM_STEP), ('+', ZOOM_STEP)):
            ttk.Button(low, text=text, width=3,
                       command=lambda f_=f_: self.side_zoom(f_)).pack(side='right', padx=1)
        ttk.Label(low, text='Zoom:').pack(side='right')
        for text, deg in (('Turn >', -45), ('< Turn', 45)):
            ttk.Button(low, text=text, width=7,
                       command=lambda d=deg: self._turn_view(d)).pack(side='right', padx=1)
        view = tk.Canvas(low_pane, width=size, height=200, bg='#eef5fb', highlightthickness=1,
                         highlightbackground='#999')
        view.pack(fill='both', expand=True)
        self.side = SideView(view, size, 200)
        self.iso = IsoView(view, size, 200)
        view.bind('<Configure>', self._on_side_size)
        view.bind('<Button-1>', self._view_press)
        view.bind('<B1-Motion>', self._view_drag)
        view.bind('<ButtonRelease-1>', lambda _e: setattr(self, 'view_drag', None))
        self.view_canvas = view

        canvas.bind('<Button-1>', self.on_press)
        canvas.bind('<B1-Motion>', self.on_drag)
        canvas.bind('<ButtonRelease-1>', self.on_release)
        canvas.bind('<Motion>', self.on_motion)

    def _draw_legend(self):
        """Colour key under the map, on one line."""
        c = self.legend
        c.delete('all')
        x = 4
        entries = [('rect', PIECE_COLOURS['full'], 'whole brick'),
                   ('rect', PIECE_COLOURS['half'], 'half'),
                   ('rect', PIECE_COLOURS['cut'], 'cut'),
                   ('rect', PALLET_FILL, 'pallet'),
                   ('rect', '#d9f2df', 'arm reaches'),
                   ('ring', STATION_COLOUR, 'next robot position'),
                   ('dot', '#d00000', 'drag: move'), ('dot', '#1f4fb0', 'turn'),
                   ('square', '#e08a1a', 'size')]
        y = 11
        for kind, colour, text in entries:
            if kind == 'rect':
                c.create_rectangle(x, y - 6, x + 18, y + 6, fill=colour, outline='#333')
            elif kind == 'ring':
                c.create_oval(x + 3, y - 6, x + 15, y + 6, outline=colour, dash=(2, 2), width=2)
            elif kind == 'dot':
                c.create_oval(x + 3, y - 6, x + 15, y + 6, fill=colour, outline='white')
            else:
                c.create_rectangle(x + 3, y - 6, x + 15, y + 6, fill=colour, outline='white')
            t = c.create_text(x + 22, y, text=text, anchor='w', fill='#333',
                              font=('TkDefaultFont', 8))
            x = c.bbox(t)[2] + 10

    def _show_help(self, key):
        shape = self.vars['shape'].get()
        if key is None:
            self.shape_help.config(text=f'{shape}: {SHAPE_HELP.get(shape, "")}.')
        else:
            self.shape_help.config(text=FIELD_HELP.get(key, ''))

    def _wheel(self, event):
        """Mouse wheel: scroll the panel under the pointer, zoom the views."""
        up = getattr(event, 'num', 0) == 4 or getattr(event, 'delta', 0) > 0
        w = event.widget
        if w is self.map.c:
            self.turn(15 if up else -15)
            return
        if w is self.view_canvas:
            self.side_zoom(ZOOM_STEP if up else 1 / ZOOM_STEP)
            return
        if isinstance(w, str) or w.winfo_class() in ('Text', 'TCombobox', 'TSpinbox'):
            return
        for scroller in self.scrollers:
            p = w
            while p is not None:
                if p is scroller.canvas:
                    scroller.scroll(-2 if up else 2)
                    return
                p = getattr(p, 'master', None)

    def zoom(self, factor):
        self.map.set_view(self.map.view * factor)
        self._draw_current()

    def zoom_fit(self):
        self.map.fit_view(self.lay or self.fitted)
        self._draw_current()

    def _draw_current(self):
        if self.drag:
            self._preview()
        else:
            self.redraw()

    # -- the custom building's corners
    def _set_points(self, text):
        if self.vars['points'].get() != text:
            self.vars['points'].set(text)

    def undo_corner(self):
        if not self.running():
            self._set_points(drop_corner(self.vars['points'].get()))

    def clear_corners(self):
        if not self.running():
            self.upload = None
            self._set_points('')
            self._fit_next = True

    def example_corners(self):
        if not self.running():
            self.upload = None
            self._set_points(layout.default_custom_points())
            self._fit_next = True

    # -- inputs
    @staticmethod
    def _spin_range(key):
        ranges = {'columns': (0, layout.MAX_COLUMNS, 1), 'rows': (0, layout.MAX_ROWS, 1),
                  'depth': (0, layout.MAX_COLUMNS, 1), 'radius': (-5, 5, 0.1),
                  'door': (0, layout.MAX_COLUMNS, 1),
                  'door_wall': (1, layout.CUSTOM_MAX_POINTS, 1),
                  'opening': (1, layout.MAX_COLUMNS, 1), 'step': (0.01, 0.055, 0.005),
                  'x': (-MAX_VIEW, MAX_VIEW, 0.05), 'y': (-MAX_VIEW, MAX_VIEW, 0.05),
                  'yaw_deg': (-180, 180, 15),
                  'supply_spacing': (0.0, layout.MAX_SUPPLY_SPACING, 0.01),
                  'spares': (0, layout.MAX_SPARES, 1)}
        lo, hi, inc = ranges[key]
        return {'from_': lo, 'to': hi, 'increment': inc}

    def _speed_chosen(self):
        """A speed choice was picked: put its numbers in the boxes."""
        name = next((k for k, v in SPEED_LABELS.items() if v == self.speed_choice.get()), None)
        if name is None:
            return
        sp = route.PRESETS[name]
        self._setting_speed = True
        for key, value in (('joint', sp.joint_rpm), ('linear', sp.linear_mm_s),
                           ('base', sp.base_mm_s)):
            self.speed_vars[key].set(f'{value:g}')
        self._setting_speed = False
        self._show_estimate()

    def _speed_typed(self):
        """A number was typed: the choice says which one it is, or own speeds."""
        if getattr(self, '_setting_speed', False):
            return
        try:
            name = route.preset_of(self.speed())
        except ValueError:
            name = None
        label = SPEED_LABELS[name] if name else OWN_SPEEDS
        if self.speed_choice.get() != label:
            self.speed_choice.set(label)
        self._show_estimate()

    def _start_estimate(self, lay):
        """Work out how long this plan takes at the real robot's speed (the
        route planner, about a second), off the window's thread."""
        if lay is None or id(lay) in self._estimates:
            self._show_estimate()
            return
        entry = [lay, None]               # the plan is kept, so its id stays its own
        self._estimates[id(lay)] = entry
        while len(self._estimates) > 20:
            self._estimates.pop(next(iter(self._estimates)))

        def work():
            try:
                entry[1] = route.estimate(lay)
            except Exception:              # a plan the estimate can't follow
                entry[1] = 0.0
        threading.Thread(target=work, daemon=True).start()

    def _show_estimate(self):
        lay = self.lay
        entry = self._estimates.get(id(lay)) if lay is not None else None
        real = entry[1] if entry and entry[0] is lay else None
        key = (id(lay), real, tuple(v.get() for v in self.speed_vars.values()))
        if key == self._estimate_key:
            return                         # nothing new (this runs every 40 ms)
        self._estimate_key = key
        if lay is None:
            text = ''
        elif real is None:
            text = 'Build time: working it out ...'
        elif not real:
            text = ''
        else:
            try:
                sp = self.speed()
                at = scaled_estimate(real, lay, sp)
                text = f'Build time: about {minutes(at)} of robot time at this speed'
                if sp != route.DEFAULT:
                    text += f' (real robot: {minutes(real)})'
                text += '.'
            except ValueError as exc:
                text = f'Speeds: {exc}'
        if self.estimate_text.cget('text') != text:
            self.estimate_text.config(text=text)

    def speed(self):
        """The speeds typed in (route.Speed); ValueError with the reason."""
        try:
            sp = route.Speed(*(float(self.speed_vars[k].get())
                               for k in ('joint', 'linear', 'base')))
        except ValueError:
            raise ValueError('a speed is not a number') from None
        if sp.problem():
            raise ValueError(sp.problem())
        return sp

    def _on_map_size(self, event):
        self.map.resize(event.width, event.height)
        self._later_redraw()

    def _on_side_size(self, event):
        self.side.resize(event.width, event.height)
        self.iso.resize(event.width, event.height)
        self._later_redraw()

    def _later_redraw(self):
        """Redraw once the window has stopped changing size (smooth resizing)."""
        if self._resize_job:
            self.root.after_cancel(self._resize_job)
        self._resize_job = self.root.after(60, self._resized)

    def _resized(self):
        self._resize_job = None
        self._draw_current()

    def side_zoom(self, factor):
        if self.look.get() == VIEW_MODES[0]:
            self.iso.zoom = min(5.0, max(0.4, self.iso.zoom * factor))
        else:
            self.side.zoom = min(4.0, max(0.5, self.side.zoom * factor))
        self._draw_side()

    def _turn_view(self, degrees):
        if self.look.get() != VIEW_MODES[0]:
            self.look.set(VIEW_MODES[0])
        self.iso.turn(degrees)
        self._draw_side()

    def _view_press(self, event):
        self.view_drag = (event.x, event.y)

    def _view_drag(self, event):
        if self.view_drag is None or self.look.get() != VIEW_MODES[0]:
            return
        x0, y0 = self.view_drag
        self.view_drag = (event.x, event.y)
        self.iso.turn(-(event.x - x0) * 0.5, (event.y - y0) * 0.3)
        if self._view_job is None:              # at most one redraw per screen frame
            self._view_job = self.root.after(16, self._view_redraw)

    def _view_redraw(self):
        self._view_job = None
        self._draw_side()

    def _course(self):
        text = self.course.get()
        return int(text.split()[-1]) - 1 if text.startswith('Course') else None

    def _draw_side(self):
        lay = self.lay or self.fitted
        if self.look.get() == VIEW_MODES[0]:
            self.iso.base = self.base
            self.iso.heading = self.heading
            self.iso.draw(lay, self.laid, self._course(), running=self.running())
            return
        self.side.look = self.look.get()
        self.side.base = self.base
        self.side.draw(lay, self.laid, self._course())

    def values(self):
        out = {k: v.get() for k, v in self.vars.items()}
        plan = self._upload_now()
        if plan is not None:
            out['doors'] = plan.doors_text()      # version 13: the uploaded plan's doorways
        return out

    def _upload_now(self):
        """The uploaded floor plan while its corners are still the ones on the
        map, else None: once a corner is moved its doorways no longer apply
        (the inside-wall guides stay on the map until the corners are
        cleared)."""
        plan = getattr(self, 'upload', None)
        if plan is None or self.vars['shape'].get() != 'custom':
            return None
        try:
            pts = layout.parse_points(self.vars['points'].get())
        except layout.LayoutError:
            return None
        same = len(pts) == len(plan.points) and all(
            math.dist(a, b) < 1e-3 for a, b in zip(pts, plan.points))
        return plan if same else None

    def upload_plan(self):
        """Version 13: read a picture of a floor plan: its outer walls become
        the custom shape's corners, its doorways the doorways, its inside
        walls a guide on the map."""
        if self.running():
            return
        from tkinter import filedialog, messagebox, simpledialog
        from brick_arm import floor_plan
        path = filedialog.askopenfilename(parent=self.root, title='Upload a floor plan',
                                          filetypes=floor_plan.FILE_DIALOG_TYPES)
        if not path:
            return
        longest = simpledialog.askfloat(
            'Size of the house',
            'How long is the longest side of the house, in metres?\n(A picture has no scale '
            f'of its own. {floor_plan.MIN_LONGEST:g} to {floor_plan.MAX_LONGEST:g} m: the '
            'house must fit inside the safety barrier.)',
            parent=self.root, initialvalue=floor_plan.DEFAULT_LONGEST,
            minvalue=floor_plan.MIN_LONGEST, maxvalue=floor_plan.MAX_LONGEST)
        if longest is None:
            return
        try:
            plan = floor_plan.read_floor_plan(path, longest)
        except layout.LayoutError as exc:
            messagebox.showerror('Floor plan', str(exc), parent=self.root)
            return
        self.upload = plan
        self.vars['shape'].set('custom')
        self.vars['closed'].set('true')
        self.vars['door'].set('0')
        self._set_points(plan.points_text())
        self.vars['supply_style'].set(layout.CUSTOM_SUPPLY_STYLE)
        self._fit_next = True
        self.schedule()

    def schedule(self, delay=None):
        self.final = None          # the inputs changed: the last run's result is old news
        if self.build_when_ready:
            self.build_when_ready = False
            self.run_text.config(text='not running (the inputs changed: press Build again)')
        if self._pending:
            self.root.after_cancel(self._pending)
        # While dragging: redraw the outline at once (one per screen frame).
        self._pending = self.root.after(15 if self.drag else (delay or 150), self.refresh)

    def set_status(self, word, text=''):
        self.status.config(text=word, bg=STATUS_COLOURS.get(word, '#777'))
        self.status_text.config(text=text)

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def _update_form(self):
        """Field visibility and shape defaults (instant)."""
        shape = self.vars['shape'].get()
        side = self.vars['robot_side'].get()
        if (shape, side) != self._last_shape:
            first = self._last_shape is None
            self._last_shape = (shape, side)
            self._fit_next = True
            if not first:              # a new shape or robot side: its own size and place
                cx, cy = layout.default_centre(shape, side)
                self.vars['x'].set(f'{cx:g}')
                self.vars['y'].set(f'{cy:g}')
                self.vars['columns'].set('0')
                self.vars['rows'].set('0')
            # Version 13: a custom shape takes its bricks along on the robot's
            # tray, so it can be built from wherever the robot starts.
            if shape == 'custom' and not first:
                self.vars['supply_style'].set(layout.CUSTOM_SUPPLY_STYLE)
            elif shape == 'custom' and self.vars['supply_style'].get() == 'grid':
                self.vars['supply_style'].set(layout.CUSTOM_SUPPLY_STYLE)
            elif shape != 'custom' and self.vars['supply_style'].get() == 'tray':
                self.vars['supply_style'].set('pallet')
            for w in self.custom_only:
                if shape == 'custom':
                    w.grid()
                else:
                    w.grid_remove()
        self._show_help(None)
        if shape == 'custom':
            try:
                text = corner_status(convert(self.values()))
                plan = self._upload_now()
                if plan is not None:               # version 13
                    text = f'Uploaded {plan.note()}. Doorways: {plan.doors_text() or "none"}.'
                self.corner_msg.config(text=text)
            except ValueError as exc:
                self.corner_msg.config(text=str(exc))
        supply = self.vars['supply_style'].get()
        for key, (lab, widget) in self.rows_widgets.items():
            if shown(key, shape, supply):
                lab.grid()
                widget.grid()
            else:
                lab.grid_remove()
                widget.grid_remove()

    def refresh(self):
        """Re-check the form: an outline at once, the full check in the background."""
        self._pending = None
        self._update_form()
        try:
            vals = convert(self.values())
        except ValueError as exc:
            self.lay = self.fitted = None
            self.checking = False
            self.set_status("CAN'T BUILD", str(exc))
            self._update_buttons()
            self.map.draw(None, message=str(exc))
            return
        if self.drag:
            if not self.running():
                self.set_status('MOVING', 'Let go of the mouse to check it.')
            self._update_buttons()
            self._preview(vals)
            return
        if self.planner.request(vals):
            self.check_now()               # known inputs: the answer is already there
            return
        self.checking = True
        if not self.running():
            self.set_status('CHECKING...', 'Working out every brick, the supply and the '
                                           'robot positions...')
        self._update_buttons()
        self._preview(vals)

    def _preview(self, vals=None):
        try:
            vals = vals or convert(self.values())
            pieces = layout.footprint(**{k: vals[k] for k in PLAN_KEYS})
        except (ValueError, layout.LayoutError):
            return
        centre = None if vals['shape'] == 'custom' else (float(vals['x']), float(vals['y']))
        self.map.draw_preview(pieces, centre)
        self._draw_overlay()
        try:
            self.map.draw_handles(handles(vals))
        except (ValueError, KeyError):
            pass

    def _poll_check(self):
        """Pick up a finished background check (every 40 ms)."""
        if not self.drag:
            self.check_now()
            self._show_estimate()
        self.root.after(40, self._poll_check)

    def check_now(self):
        """Pick up a check that is already done (known inputs), without waiting."""
        result = self.planner.latest()
        if result is not None:
            self._apply(result)

    def _apply(self, check):
        self.checking = False
        self.lay, self.fitted = check.lay, check.fitted
        self._start_estimate(self.lay)
        if self.lay is not None and self.final and not self.running():
            self.set_status(*self.final)
        elif not self.running():
            self.set_status(check.status, check.text)
        self._update_buttons()
        self._show_start()
        shown_lay = self.lay or self.fitted
        options = ['All courses'] + ([f'Course {c + 1}' for c in range(shown_lay.rows)]
                                     if shown_lay else [])
        self.course_box.config(values=options)
        if self.course.get() not in options:
            self.course.set('All courses')
        if shown_lay is not None and not self.drag and (self._fit_next
                                                        or self._outside_view(shown_lay)):
            self.map.fit_view(shown_lay)
            self._fit_next = False
        self.redraw()
        if self.build_when_ready:
            self.build_when_ready = False
            if self.lay is not None:
                self.build()
            else:
                self.run_text.config(text='not started: the inputs can\'t be built as they '
                                          'are (see the check above)')

    def _outside_view(self, lay):
        """True if part of the plan (or a robot position) is off the map."""
        (x0, y1), (x1, y0) = self.map.world(0, 0), self.map.world(self.map.w, self.map.h)
        pts = [(t.x, t.y) for t in lay.slots] + list(lay.stations)
        return any(not (x0 + 0.1 < x < x1 - 0.1 and y0 + 0.1 < y < y1 - 0.1) for x, y in pts)

    def _update_buttons(self):
        ready = (self.lay is not None or self.checking) and not self.drag
        if self.fitted and not self.checking:
            self.fit_btn.pack(fill='x', before=self.build_btn.master)
        else:
            self.fit_btn.pack_forget()
        self.build_btn.state(['!disabled'] if ready and not self.running() else ['disabled'])
        self.stop_btn.state(['!disabled'] if self.running() else ['disabled'])

    def redraw(self):
        self._redraw()
        if not self.running():
            try:
                self.map.draw_handles(handles(convert(self.values())))
            except (ValueError, KeyError):
                pass

    def _redraw(self):
        self.map.base = self.base
        self.map.heading = self.heading
        course = self._course()
        if self.lay is not None:
            self.map.draw(self.lay, course, self.laid, taken=self.taken,
                          start=self.start_slot())
        elif self.fitted is not None:
            asked = layout.footprint(**convert(self.values()))
            self.map.draw(self.fitted, course, (), asked=asked,
                          message='Dashed: where you put it (red = out of reach). Solid: the '
                                  'nearest place where it fits - press "Move into reach".')
        else:
            centre, asked = None, ()
            try:
                centre = (float(self.vars['x'].get()), float(self.vars['y'].get()))
                asked = layout.footprint(**convert(self.values()))
            except (ValueError, layout.LayoutError):
                pass
            self.map.draw(None, message=self.status_text.cget('text'), centre=centre,
                          asked=asked)
        self._draw_overlay()
        self._draw_side()

    def _draw_overlay(self):
        """On top of the map: a custom building's corners, and where the
        base was sent (until it gets there)."""
        if self.vars['shape'].get() == 'custom':
            try:
                pts = layout.parse_points(self.vars['points'].get())
            except layout.LayoutError:
                pts = []
            closed = self.vars['closed'].get() == 'true'
            plan = getattr(self, 'upload', None)
            if plan is not None:                   # version 13: inside walls, not built
                for a, b in plan.guides:
                    self.map.c.create_line(*self.map.px(*a), *self.map.px(*b), fill=GUIDE_COLOUR,
                                           width=3, dash=(6, 4))
            self.map.draw_corners(pts, closed, editable=not self.running())
        if self.goal is not None and self.running():
            self.map.draw_goal(self.goal)

    def move_into_reach(self):
        f = self.fitted
        if f is None:
            return
        self.vars['x'].set(f'{f.wall_x:g}')
        self.vars['y'].set(f'{f.wall_y:g}')
        if f.shape != 'circle':
            self.vars['yaw_deg'].set(f'{round(math.degrees(f.wall_yaw), 1):g}')

    def _grab_radius(self):
        return 9 / self.map.scale            # 9 pixels, in metres

    def on_press(self, event):
        """Pick up a handle or the structure, or put the centre where clicked."""
        self.drag = None
        self.map.c.focus_set()                  # the move keys work after a click on the map
        if self.running():
            return
        x, y = self.map.world(event.x, event.y)
        thing = self.map.thing_at(event.x, event.y)
        if self.start_mode.get() == 'manual' and thing and thing[0] == 'slot' and \
                self.lay is not None:
            s = self.lay.slots[thing[1]]              # version 12: the starting brick
            self.start_pick = (s.x, s.y)
            self._show_start()
            self.redraw()
            return
        if self.vars['shape'].get() == 'custom':
            self._press_custom(event, x, y)
            return
        try:
            vals = convert(self.values())
        except ValueError:
            vals = None
        handle = handle_at(vals, x, y, self._grab_radius()) if vals else None
        thing = self.map.thing_at(event.x, event.y)
        if handle is None and vals and thing and thing[0] == 'slot' and self.lay is not None:
            handle = 'move'
        if handle == 'move':
            self.drag = ('move', (x - float(vals['x']), y - float(vals['y'])))
        elif handle:
            self.drag = (handle, (0.0, 0.0))
        else:                                    # empty ground: centre goes here
            self.vars['x'].set(f'{snap(x):g}')
            self.vars['y'].set(f'{snap(y):g}')
            self.drag = ('move', (0.0, 0.0))

    def _press_custom(self, event, x, y):
        """Custom shape: a corner = drag it; a brick = drag the whole
        building; empty ground = a new corner there."""
        points = self.vars['points'].get()
        k = corner_at(points, x, y, self._grab_radius() * 1.3)
        thing = self.map.thing_at(event.x, event.y)
        if k is not None:
            self.drag = ('corner', k)
        elif thing and thing[0] == 'slot':
            self.drag = ('shift', (x, y, points))
        else:
            self._set_points(add_corner(points, x, y))

    def on_drag(self, event):
        if not self.drag or self.running():
            return
        x, y = self.map.world(event.x, event.y)
        if self.drag[0] == 'corner':
            self._set_points(move_corner(self.vars['points'].get(), self.drag[1], x, y,
                                         self.vars['closed'].get() == 'true'))
            return
        if self.drag[0] == 'shift':
            x0, y0, points = self.drag[1]
            self._set_points(shift_corners(points, x - x0, y - y0))
            return
        try:
            vals = convert(self.values())
        except ValueError:
            return
        for key, value in drag_update(vals, self.drag[0], x, y, self.drag[1]).items():
            if str(self.vars[key].get()) != f'{value:g}':
                self.vars[key].set(f'{value:g}')

    def on_release(self, _event):
        if self.drag:
            self.drag = None
            self.schedule()

    def on_motion(self, event):
        try:
            x, y = self.map.world(event.x, event.y)
            handle = handle_at(convert(self.values()), x, y, self._grab_radius())
        except ValueError:
            handle = None
        if handle is None and self.vars['shape'].get() == 'custom':
            x, y = self.map.world(event.x, event.y)
            if corner_at(self.vars['points'].get(), x, y, self._grab_radius() * 1.3) is not None:
                handle = 'move'
        cursors = {'move': 'fleur', 'turn': 'exchange', 'size': 'sb_h_double_arrow'}
        self.map.c.config(cursor=cursors.get(handle, '') if not self.running() else '')
        lay = self.lay or self.fitted
        thing = self.map.thing_at(event.x, event.y) if lay else None
        if thing is None:
            x, y = self.map.world(event.x, event.y)
            self.hover.config(text=f'({x:.2f}, {y:.2f}) m, {math.hypot(x, y):.2f} m from '
                                   f'the robot')
        elif thing[0] == 'slot':
            self.hover.config(text=slot_info(lay, thing[1]))
        else:
            self.hover.config(text=supply_info(lay, thing[1]))

    # -- moving the robot (while the task runs)
    def _start_mover(self):
        """Start `move_base serve:=true` next to the build: it stays running
        and sends each move the moment a key or button asks for it."""
        self._stop_mover()
        cmd = ['ros2', 'run', 'brick_arm', 'move_base', '--ros-args', '-p', 'serve:=true']
        try:
            self.mover = subprocess.Popen(cmd, stdin=subprocess.PIPE, text=True, bufsize=1,
                                          start_new_session=True)
        except OSError:
            self.mover = None

    def _stop_mover(self):
        if self.mover is not None:
            try:
                self.mover.stdin.close()
            except OSError:
                pass
            try:
                self.mover.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.mover.pid, signal.SIGKILL)
            self.mover = None

    def _send_line(self, line):
        """Send one line ("goal X Y", "next", "drive WORD" or "build") to the
        running task. True if sent."""
        if not self.running():
            self.run_text.config(text='the controls move the robot while it runs: press '
                                      'Build in Gazebo first')
            return False
        if self.mover is not None and self.mover.poll() is None:
            try:
                self.mover.stdin.write(line + '\n')
                self.mover.stdin.flush()
                return True
            except (OSError, ValueError):
                self.mover = None
        # no helper: one move_base run for this move (slower to start)
        words = line.split()
        if words[0] in ('drive', 'build'):
            return False                      # driving needs the running helper
        args = ['-p', 'next:=true'] if words[0] == 'next' else [
            '-p', f'x:={float(words[1]):g}', '-p', f'y:={float(words[2]):g}']
        try:
            subprocess.Popen(['ros2', 'run', 'brick_arm', 'move_base', '--ros-args'] + args,
                             start_new_session=True)
        except OSError as exc:
            self.run_text.config(text=f'could not send the move: {exc}')
            return False
        return True

    def move_next(self):
        if self.move_ask and self.move_ask[1] and self._send_line('next'):
            self.goal = tuple(self.move_ask[1])
            self._moved_note()
        elif self.running():
            self.run_text.config(text='there is no next position yet: the robot asks to be '
                                      'moved when everything in reach is built')

    def hold(self, source, word):
        """A drive key or button went down: send its word now and every
        HEARTBEAT_MS while it is held (the robot stops by itself if the
        words stop coming)."""
        if not self.running():
            self._send_line('drive stop')          # says why nothing moves
            return
        timer = self._release.pop(source, None)
        if timer is not None:
            self.root.after_cancel(timer)          # key repeat: still held
        new = source not in self.held
        self.held[source] = word
        if new:
            v = int(round(float(self.drive_speed.get()) / 10) * 10)
            if self._sent_speed != v:            # the robot drives at the slider's speed
                if self._send_line(f'drive speed {v}'):
                    self._sent_speed = v
            both = drive.combine(list(self.held.values()))
            self._send_line(f'drive {both}')
            self.run_text.config(text=f'driving {both.replace("_", " and ")}: let go to stop')
        if self._beat is None:
            self._beat = self.root.after(HEARTBEAT_MS, self._heartbeat)

    def let_go(self, source):
        """A drive key or button came up (after RELEASE_MS, so a key's own
        repeat does not count as letting go)."""
        if source not in self.held or source in self._release:
            return
        self._release[source] = self.root.after(RELEASE_MS, lambda: self._released(source))

    def _released(self, source):
        self._release.pop(source, None)
        self.held.pop(source, None)
        if self.held:
            self._send_line(f'drive {drive.combine(list(self.held.values()))}')
        else:
            self._send_line('drive stop')
            self.run_text.config(text='stopped: press B to build from here, N to drive to the '
                                      'suggested position, or hold a key to drive on')

    def _heartbeat(self):
        self._beat = None
        if self.held and self.running():
            self._send_line(f'drive {drive.combine(list(self.held.values()))}')
            self._beat = self.root.after(HEARTBEAT_MS, self._heartbeat)
        elif self.held:
            self.held.clear()

    def _show_drive_speed(self):
        v = int(round(float(self.drive_speed.get()) / 10) * 10)
        self.drive_speed_text.config(text=f'{v} mm/s (real time)  + / -')

    def send_drive_speed(self):
        """Send the slider's speed: it takes effect at once, also mid-drive."""
        v = int(round(float(self.drive_speed.get()) / 10) * 10)
        self.drive_speed.set(v)
        self._show_drive_speed()
        if self.running() and self._send_line(f'drive speed {v}'):
            self._sent_speed = v

    def change_drive_speed(self, word):
        """+ / - (or E / Q): a step faster or slower, also mid-drive."""
        self.drive_speed.set(int(drive.next_speed(float(self.drive_speed.get()), word)))
        self.send_drive_speed()

    def build_here(self):
        if self._send_line('build'):
            self.run_text.config(text='build here sent: the robot builds what it can reach '
                                      'from where it stands')

    def tray_loaded(self):
        """Version 13: R: the bricks are on the robot's tray, carry on."""
        if self._send_line('drive loaded'):
            self.run_text.config(text='tray loaded sent: the robot carries on building')

    def _moved_note(self):
        self.run_text.config(text=f'move sent to ({self.goal[0]:.2f}, {self.goal[1]:.2f}): '
                                  f'the robot lays the brick in its hand (if any), folds the '
                                  f'arm, checks the way is clear and drives')
        self._show_alert()
        self.redraw()

    def _key(self, event):
        """W A S D / arrows (held: drive), B or Enter (build here), N (next
        position): the robot controls (not while typing)."""
        try:
            cls = event.widget.winfo_class()
        except (AttributeError, self.tk.TclError):
            cls = ''
        if cls in TYPING:
            return None
        key = (event.keysym or '').lower()
        word = drive_word(key)
        if word is not None:
            self.hold(('key', key), word)
            return 'break'
        if key in SPEED_KEYS:                        # version 12: + / - while driving
            self.change_drive_speed(SPEED_KEYS[key])
            return 'break'
        if key in BUILD_KEYS or key in ('n', 'r'):
            now = time.monotonic()
            if now - self._key_time.get(key, 0.0) < 0.5:   # key repeat
                self._key_time[key] = now
                return 'break'
            self._key_time[key] = now
            {'n': self.move_next, 'r': self.tray_loaded}.get(key, self.build_here)()
            return 'break'
        return None

    def _key_up(self, event):
        key = (event.keysym or '').lower()
        if drive_word(key) is not None:
            self.let_go(('key', key))
            return 'break'
        if key in BUILD_KEYS or key in ('n', 'r'):
            self._key_time[key] = 0.0
        return None

    def _show_alert(self):
        if getattr(self, 'tray_ask', None):
            self.alert.config(text='LOAD THE TRAY: ' + self.tray_ask, bg=STATION_COLOUR)
            self.next_btn.pack_forget()
        elif self.move_ask:
            text, to, k = self.move_ask
            self.alert.config(text='MOVE THE ROBOT: ' + text, bg=STATION_COLOUR)
            self.next_btn.pack(fill='x', pady=(2, 0))
        else:
            self.alert.config(text='', bg=self.root.cget('bg'))
            self.next_btn.pack_forget()
        text = (f'base at ({self.base[0]:.2f}, {self.base[1]:.2f}), facing '
                f'{math.degrees(self.heading):.0f} deg')
        if self.goal is not None and self.running():
            text += f'  ->  going to ({self.goal[0]:.2f}, {self.goal[1]:.2f})'
        elif not self.running():
            text += '  (start a build to use the controls)'
        self.base_text.config(text=text)
        for b in [self.next_btn] + self.jog_btns:
            b.state(['!disabled'] if self.running() else ['disabled'])

    def turn(self, degrees):
        if self.running() or self.vars['shape'].get() in ('custom', 'circle'):
            return
        try:
            yaw = float(self.vars['yaw_deg'].get()) + degrees
        except ValueError:
            yaw = 0.0
        yaw = (yaw + 180) % 360 - 180
        self.vars['yaw_deg'].set(f'{yaw:g}')

    def reset(self):
        for key, value in defaults().items():
            self.vars[key].set(str(value))
        self._fit_next = True

    # -- running the simulation
    def command(self):
        return command(self.lay, self.speed(), self.gui.get(), self.fault.get(),
                       'rotated' if self.rotated.get() else '', self.auto_move.get(),
                       self.fast_sim.get(), self.start_slot())

    def start_slot(self):
        """The starting brick (slot index) picked on the map, or None for an
        automatic start (version 12)."""
        if self.start_mode.get() != 'manual':
            return None
        return start_slot_for(self.lay, self.start_pick)

    def _start_mode_changed(self):
        self._show_start()
        self.redraw()

    def _show_start(self):
        i = self.start_slot()
        if self.start_mode.get() != 'manual':
            text = 'the robot chooses which brick to start from'
        elif i is None:
            text = 'click a brick on the plan to start from (any course: the bottom one under it)'
        else:
            s = self.lay.slots[i]
            text = (f'starts at slot {i + 1} (course 1, at {s.x:.2f}, {s.y:.2f}); then each '
                    f'course goes on from there')
        self.start_text.config(text=text)

    def build(self):
        """Build the plan for the inputs as they are now: never an older one.
        If they are still being checked, build as soon as the check passes."""
        if self.running() or self.drag:
            return
        if self._pending:                       # an edit not checked yet
            self.root.after_cancel(self._pending)
            self.refresh()
        if self.checking:
            self.build_when_ready = True
            self.run_text.config(text='will start as soon as the check is done ...')
            return
        self.build_when_ready = False
        if self.lay is None:
            return
        try:
            cmd = self.command()
        except ValueError as exc:
            self.set_status("CAN'T BUILD", f'Speeds: {exc}')
            return
        print(' '.join(cmd))
        sys.stdout.flush()
        if shutil.which('ros2') is None:
            self.set_status("CAN'T BUILD", 'ros2 is not on PATH: source ROS (source '
                                           'install/setup.bash) and start wall_gui again.')
            return
        self.laid = set()
        self.taken = set()          # supply bricks picked up
        self._sent_speed = None     # version 12: the drive speed goes before the first drive
        self.final = None
        self.stopping = False
        self.base = (0.0, 0.0)
        self.goal = None
        self.move_ask = None
        self.tray_ask = None
        self.progress.config(maximum=self.lay.count, value=0)
        self.proc = subprocess.Popen(cmd, start_new_session=True, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        self._start_mover()
        self.set_status('STARTING', 'Gazebo is starting; the arm begins once the '
                                    'controllers are up. The full log is in the terminal.')
        self.run_text.config(text='starting ...')
        self.refresh()

    def _read(self, proc):
        for line in proc.stdout:
            self.lines.put(line)
        self.lines.put(None)

    def _poll(self):
        try:
            while True:
                line = self.lines.get_nowait()
                if line is None:
                    self._ended()
                    continue
                sys.stdout.write(line)
                self._event(parse_line(line))
        except queue.Empty:
            pass
        self.root.after(200, self._poll)

    def _event(self, ev):
        if ev is None:
            return
        kind = ev[0]
        if kind == 'placed':
            _, done, total, err, brick, slot = ev
            self.laid.add(done - 1 if slot is None else slot)
            self.taken.add(brick)
            self.progress.config(maximum=total, value=done)
            self.set_status('RUNNING', f'{done} of {total} pieces laid.')
            self.run_text.config(text=f'piece {done} laid {err:.1f} mm from its slot')
            self.redraw()
        elif kind == 'working':
            if self.status.cget('text') != 'RUNNING':
                total = int(float(self.progress.cget('maximum')))
                self.set_status('RUNNING', f'{len(self.laid)} of {total} pieces laid.')
            self.run_text.config(text=ev[1])
        elif kind == 'note':
            self.run_text.config(text=ev[1])
        elif kind == 'tray':
            self.tray_ask = ev[1]
            self.set_status('LOAD THE TRAY', 'The tray on the robot is empty. Load it from '
                                             'the delivery pallets, then press R (Tray '
                                             'loaded).')
            self.root.bell()
            self._show_alert()
        elif kind == 'tray_done':
            self.tray_ask = None
            self.set_status('RUNNING', 'tray loaded: ' + ev[1])
            self._show_alert()
        elif kind == 'move':
            self.move_ask = ev[1:]
            self.set_status('MOVE THE ROBOT', 'Everything in reach is built. Press "Move to '
                                              'the next position" (or move it with the '
                                              'arrows); it carries on by itself.')
            self.root.bell()
            self._show_alert()
            self.redraw()
        elif kind == 'base':
            self.base = (ev[1], ev[2])
            self.heading = math.radians(ev[3]) if len(ev) > 3 else 0.0
            if self.goal is not None and math.dist(self.base, self.goal) < 0.03:
                self.goal = None
            if self.move_ask and self.move_ask[1] and math.dist(self.base,
                                                                self.move_ask[1]) < 0.05:
                self.move_ask = None
                self.set_status('RUNNING', f'moved to ({ev[1]:.2f}, {ev[2]:.2f}): building')
            self._show_alert()
            self.redraw()
        elif kind == 'driving':
            _, words, x, y, deg, mm_s, factor = ev
            self.base, self.heading = (x, y), math.radians(deg)
            limit = (f' (Gazebo runs at {factor:.2f} x real time: that is the most it can do '
                     f'on your clock)') if factor else ''
            self.base_text.config(text=f'driving {words} at {mm_s:.0f} mm/s real time{limit}')
            self.redraw()
        elif kind == 'speed':
            self.drive_speed.set(int(round(ev[1])))
            self._show_drive_speed()
        elif kind == 'refused':
            self.goal = None
            self.run_text.config(text=ev[1])
            self.root.bell()
            self._show_alert()
            self.redraw()
        elif kind == 'finished':
            self.final = ('FINISHED', ev[1] + '. Press Stop to close Gazebo.')
            self.set_status(*self.final)
        elif kind in ('stopped', 'failed'):
            if self.stopping or (self.final and self.final[0] == 'FINISHED'):
                return             # Gazebo shutting down after Stop / after finishing
            self.final = ('STOPPED', ev[1])
            self.set_status(*self.final)

    def _ended(self):
        self.run_text.config(text='simulation ended')
        self._stop_mover()
        self.move_ask = None
        self.tray_ask = None
        self.goal = None
        self._show_alert()
        if self.status.cget('text') in ('RUNNING', 'STARTING'):
            self.final = ('STOPPED', 'The simulation ended before the structure was '
                                     'finished; see the terminal.')
        self.refresh()

    def stop(self):
        self._stop_mover()
        if self.running():
            self.stopping = True
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
            if self.status.cget('text') != 'FINISHED':
                self.final = ('STOPPED', 'Stopped by you.')
            self.set_status(*self.final)

    def quit(self):
        self.stop()
        self.root.destroy()


def main(argv=None):
    check_layout_module()
    try:
        import tkinter as tk
    except ImportError:
        print('wall_gui needs Tk: sudo apt install python3-tk  (or use: '
              'ros2 run brick_arm wall_input)')
        return 1
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        print(f'cannot open a window ({exc}); is DISPLAY set? On WSL use WSLg '
              f'(Windows 11) or run: ros2 run brick_arm wall_input')
        return 1
    App(root)
    root.mainloop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
