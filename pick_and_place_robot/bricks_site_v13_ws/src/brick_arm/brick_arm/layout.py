"""Work out where the bricks go from the user's structure inputs.

Inputs:

  * shape: what to build (seen from above)
      - "straight":  a straight wall, `columns` bricks long
      - "curve":     an arc, `columns` bricks long, bent with `radius` metres
                     (radius > 0 bends round the robot, < 0 bends away)
      - "circle":    a closed ring of `columns` bricks per course
      - "box":       a square enclosure, `columns` bricks a side
      - "rectangle": an enclosure `columns` bricks long and `depth` deep
      - "arch":      a wall `columns` bricks wide, seen from the FRONT, with a
                     stepped (corbelled) arch opening in the middle: the opening
                     is `opening` bricks wide at the bottom and every course
                     steps in by `step` metres on both sides until it closes.
                     Bricks stay flat, so the gripper can lay them; a round
                     arch of wedge-shaped bricks is NOT supported (see README).
  * rows: how many courses high
  * x, y: where the middle of the structure sits on the ground
  * yaw: which way it faces (deg, 0 = along world x); a circle ignores it
  * bond: "running" (every second course shifted half a brick, like a real
    wall; straight walls and arches then need a half brick at each end of the
    shifted courses, and boxes overlap their corners with cut pieces) or
    "stack" (every piece a full-length brick, each straight on the one below;
    a box or rectangle then has butt-jointed corners).
  * supply_style: "pallet" (default: the supply bricks come stacked in
    layers on wooden pallets, like a delivery on a building site) or "grid"
    (one brick per spot on the ground, `supply_spacing` apart).
  * supply_spacing: grid style only: centre-to-centre distance of the supply
    bricks on the ground (not the 5 mm joint between bricks in the structure).
  * spares: extra whole bricks in the supply, used when a brick has to be
    replaced (for example it fell over).

From these it computes:

  * the slots (pieces), built course by course. Pieces are whole bricks,
    half bricks or cut pieces where a run doesn't fit whole bricks;
  * the supply bricks: one per piece plus the spares, on the side of the
    base away from the structure. Pallet style: whole bricks on one pallet
    (a second one past PALLET_MAX_LAYERS layers), half bricks and cut pieces
    on their own pallet; the bricks lie end to end in lines, with a gap
    between the lines for the gripper fingers, in up to PALLET_MAX_LAYERS
    layers. Lower brick numbers lie higher, so the arm always takes the top
    brick. Grid style: rows and columns on the ground;
  * a travel height that clears the finished structure and the pallet
    stacks by LIFT.

Every pick, place and travel point is checked with the inverse kinematics,
so a structure the arm cannot build is rejected before Gazebo starts.

Plain Python (no ROS) so the launch file, brick_place, wall_inspector,
wall_input and the tests all use the same plan. Preview a plan from the
package folder with:

    python3 -m brick_arm.layout --shape circle --columns 10 --rows 2
"""

import argparse
import functools
import math
import random
from dataclasses import dataclass, replace

from brick_arm import kinematics

# Brick types (sizes in metres, as made; joint = the mortar joint between
# bricks in a course). For all but 'v9', width + joint is exactly half of
# length + joint (the "coordinating" size), so walls meeting at a corner
# interlock with whole bricks: no cut pieces, half bricks only at free ends
# and door jambs. The size in use is set with set_brick() (plan(brick=...)).


@dataclass(frozen=True)
class BrickType:
    key: str
    name: str
    length: float
    width: float
    height: float
    joint: float
    density: float = 1800.0   # kg/m^3 (solid clay brick)
    friction: float = 0.65    # brick on brick (clay, dry)

    @property
    def mass(self):
        return round(self.density * self.length * self.width * self.height, 3)

    @property
    def module(self):
        """Length + joint: one brick along a wall."""
        return self.length + self.joint

    @property
    def interlocks(self):
        """True when two widths + two joints make one brick + joint, so
        corners bond with whole bricks."""
        return abs(2 * (self.width + self.joint) - self.module) < 0.0015

    def label(self):
        mm = lambda v: f'{v * 1000:g}'  # noqa: E731
        return (f'{self.name}: {mm(self.length)} x {mm(self.width)} x {mm(self.height)} mm, '
                f'{mm(self.joint)} mm joint, {self.mass:.2f} kg')


BRICK_TYPES = {
    'uk': BrickType('uk', 'UK / EU standard', 0.215, 0.1025, 0.065, 0.010, 1850),
    'us': BrickType('us', 'US modular', 0.1937, 0.0921, 0.0572, 0.0095, 1900),
    'india': BrickType('india', 'India modular (IS 1077)', 0.190, 0.090, 0.090, 0.010, 1800),
    'de_nf': BrickType('de_nf', 'German NF', 0.240, 0.115, 0.071, 0.010, 1800),
    'au': BrickType('au', 'Australian standard', 0.230, 0.110, 0.076, 0.010, 1750),
    'v9': BrickType('v9', 'Version 9 brick', 0.220, 0.100, 0.065, 0.005,
                    2.5 / (0.22 * 0.10 * 0.065), 0.8),
}
DEFAULT_BRICK = 'uk'
# Limits for a custom size (the gripper opens to 0.18 m; the arm carries 5 kg).
CUSTOM_LIMITS = {'length': (0.15, 0.30), 'width': (0.06, 0.115),
                 'height': (0.04, 0.10), 'joint': (0.003, 0.015)}

BRICK = BRICK_TYPES[DEFAULT_BRICK]
BRICK_LENGTH = BRICK.length
BRICK_WIDTH = BRICK.width
BRICK_HEIGHT = BRICK.height
BRICK_MASS = BRICK.mass
JOINT_GAP = BRICK.joint  # gap between neighbouring bricks in a course
HALF_LENGTH = (BRICK_LENGTH - JOINT_GAP) / 2  # half + gap + half = one brick


def turn_period(length, width=None):
    """A brick looks the same turned 180 deg; a square piece (a half brick
    is 102.5 x 102.5 mm) turned 90 deg. Version 11: the camera and Gazebo
    may name a square piece's heading 90 deg apart."""
    width = BRICK_WIDTH if width is None else width
    return math.pi / 2 if abs(length - width) < 0.012 else math.pi


def heading_gap(a, b, period=math.pi):
    """Smallest difference between two headings repeating every `period`."""
    return abs((a - b + period / 2) % period - period / 2)


NEXT_PIECE = 0.30       # m: pieces of a course whose centres are this near are neighbours


def course_walk(slots, start):
    """Indexes into `slots` (one course) in the order a mason walks it from
    slots[start]: one way along the wall to its end (or all the way round a
    closed course), then from the start the other way; past a doorway it
    goes on from the nearest piece not laid yet. Ties go the way the plan
    numbers the pieces."""
    left = set(range(len(slots))) - {start}
    order = [start]

    def gap(a, b):
        return math.hypot(slots[a].x - slots[b].x, slots[a].y - slots[b].y)

    def walk(k):
        while True:
            near = [j for j in left if gap(k, j) < NEXT_PIECE]
            if not near:
                return
            k = min(near, key=lambda j: (round(gap(k, j), 3), -slots[j].column))
            left.remove(k)
            order.append(k)

    walk(start)
    walk(start)                     # the other way from the start (an open wall)
    while left:                     # the far side of a doorway
        k = min(left, key=lambda j: gap(order[-1], j))
        left.remove(k)
        order.append(k)
        walk(k)
    return order


def course_is_ring(slots):
    """True if a course closes on itself (a room, box or circle with no
    doorway): walked from its first piece, it comes round to the start."""
    if len(slots) < 3:
        return False
    order = course_walk(slots, 0)
    last = slots[order[-1]]
    return all(math.hypot(slots[a].x - slots[b].x, slots[a].y - slots[b].y) < NEXT_PIECE
               for a, b in zip(order, order[1:])) and \
        math.hypot(last.x - slots[0].x, last.y - slots[0].y) < NEXT_PIECE


def start_order(lay, start=None):
    """Version 12: the order to lay the slots (indexes) when the user picks
    the starting brick (`start`, a slot index; None = the plan's own order).
    Course by course; in each course it starts at the piece over (or
    nearest) the chosen one and walks the wall from there (course_walk): a
    closed course goes round, an open wall goes to its end, then from the
    start back to its other end."""
    if start is None or not 0 <= start < lay.count:
        return list(range(lay.count))
    sx, sy = lay.slots[start].x, lay.slots[start].y
    order = []
    for c in sorted({s.course for s in lay.slots}):
        idx = [i for i, s in enumerate(lay.slots) if s.course == c]
        k = min(range(len(idx)),
                key=lambda j: math.hypot(lay.slots[idx[j]].x - sx, lay.slots[idx[j]].y - sy))
        order += [idx[j] for j in course_walk([lay.slots[i] for i in idx], k)]
    return order


def start_slot_at(lay, x, y):
    """The bottom-course slot (index) nearest (x, y): the starting brick the
    user picked by clicking the plan (any course: the one under it)."""
    bottom = [i for i, s in enumerate(lay.slots) if s.course == 0]
    if not bottom:
        return None
    return min(bottom, key=lambda i: math.hypot(lay.slots[i].x - x, lay.slots[i].y - y))


MIN_PIECE = 0.06         # shortest cut piece the gripper can handle
BONDS = ('running', 'stack')
SHAPES = ('straight', 'curve', 'circle', 'box', 'rectangle', 'arch', 'room', 'custom')
API_VERSION = 7          # wall_input / the launch file refuse an older layout.py

# Default structure: a straight 10-brick wall, 5 wide x 2 high, running bond.
DEFAULT_SHAPE = 'straight'
DEFAULT_COLUMNS = 5
DEFAULT_ROWS = 2
DEFAULT_X = 0.30
DEFAULT_Y = 1.00
DEFAULT_YAW_DEG = 0.0
DEFAULT_BOND = 'running'
DEFAULT_DEPTH = 3        # rectangle: bricks along the short sides
DEFAULT_RADIUS = 1.0     # curve: bend radius (m)
DEFAULT_SPARES = 2       # extra whole bricks ready for repairs
# Bricks per course when `columns` isn't given (0 or None).
SHAPE_COLUMNS = {'straight': 5, 'curve': 5, 'circle': 12, 'box': 3, 'rectangle': 4,
                 'arch': 6, 'room': 6, 'custom': 4}   # custom: the walls (set by the points)
SHAPE_ROWS = {'arch': 5, 'room': 4, 'custom': 3}  # other shapes: DEFAULT_ROWS
SHAPE_DEPTH = {'rectangle': DEFAULT_DEPTH, 'room': 4}   # short sides when depth is 0
DEFAULT_DOOR = 2            # room: doorway width in bricks
ROOM_SIDE_MIN = 1           # room: whole bricks kept each side of the doorway
# Centre when x/y aren't given (None). A circle is a work area built round
# the robot, so it is centred on the base; the robot must stand inside it.
SHAPE_CENTRE = {'circle': (0.0, 0.0), 'custom': (0.0, 1.0)}  # others: (DEFAULT_X, DEFAULT_Y)
# Smallest ring round the robot: fewer bricks and the ring comes inside the
# gripper's nearest reach (0.42 m on the ground) or onto the base.
CIRCLE_MIN_COLUMNS = 11
# Where the robot stands for a circle: 'inside' the ring (the default work
# area above) or 'outside' it, building the ring from one side.
ROBOT_SIDES = ('inside', 'outside')
DEFAULT_ROBOT_SIDE = 'inside'
CIRCLE_OUTSIDE_COLUMNS = 10      # default ring with the robot outside it
CIRCLE_OUTSIDE_CENTRE = (DEFAULT_X, DEFAULT_Y)
CIRCLE_OUTSIDE_MIN_COLUMNS = 6   # smallest ring circle_slots() makes
DEFAULT_OPENING = 2      # arch: opening width at the bottom, in bricks
DEFAULT_STEP = 0.05      # arch: how far each course steps in (m)
MAX_STEP = BRICK_LENGTH / 4   # more overhang than this needs mortar
ARCH_CLOSE = BRICK_LENGTH - 2 * 0.05   # a gap this small is bridged by one brick

LIFT = 0.30              # clearance above the supply bricks and the wall top
PLACE_CLEARANCE = 0.005  # release this far above the final resting height
HOME = (0.90, 0.0, 0.95)   # high enough to clear a full pallet (0.62 m) under it

MAX_COLUMNS = 20
MAX_ROWS = 10
MAX_SPARES = 30
MIN_CURVE_RADIUS = 0.30

# Supply grid: long side of each brick along world x.
SUPPLY_PITCH = 0.25          # default centre-to-centre spacing, both directions
# Smallest spacing: along x a brick plus 2 cm; across, the open fingers
# (8.5 cm each side of a brick's centre line) plus 1 cm before the next brick.
MIN_SUPPLY_SPACING = BRICK_LENGTH + 0.02
MAX_SUPPLY_SPACING = 0.40
SUPPLY_COLUMNS = 6           # bricks per supply row (along world x)
SUPPLY_MAX_ROWS = 8          # rows tried before giving up
SUPPLY_GRID_ORIGIN = (0.10, 0.70)  # first brick; y side flips away from the wall
SUPPLY_MIN_RADIUS = 0.70     # keep supply bricks away from the base
SUPPLY_WALL_MARGIN = 0.15    # free ground between the supply and the wall
ZONE_GAP = 0.15              # extra free ground between the full and half zones
SUPPLY_MAX_COLUMNS = 8       # widest supply row tried
WALL_MIN_RADIUS = 0.35       # no part of the wall closer than this to the base axis

# Open gripper fingers, seen from above (must match the URDF and brick_place):
# each finger is FINGER_LENGTH along the brick and FINGER_THICK across, its
# inner face FINGER_OPEN from the brick's centre line.
FINGER_OPEN = 0.07
FINGER_THICK = 0.015
FINGER_LENGTH = 0.04
FINGER_MARGIN = 0.003        # free space kept round each finger

# Pallet supply. Whole bricks lie end to end in lines along the pallet; the
# lines are PALLET_PITCH apart so the open fingers fit between them (see
# finger_rects: the finger reaches FINGER_OPEN + FINGER_THICK + FINGER_MARGIN
# = 0.088 m from the brick's centre line, the next brick starts at
# PALLET_PITCH - BRICK_WIDTH / 2 = 0.10 m). Layers are stacked straight on top
# of each other, so the gaps run all the way down.
SUPPLY_STYLES = ('pallet', 'pile', 'grid', 'tray')
DEFAULT_SUPPLY_STYLE = 'pallet'
CUSTOM_SUPPLY_STYLE = 'tray'   # version 13: what a custom shape uses unless told otherwise

# Version 13: the bricks ride on the robot. A tray at the back of the chassis,
# behind the arm, holds one line of TRAY_LINE bricks across the robot, stacked
# TRAY_LAYERS high (the open fingers clear the pedestal and the line is
# picked from the top down, as from a pallet). Nothing has to be found room
# for on the ground beside each robot position, so the robot can build from
# anywhere it can stand. When the tray is empty a person loads it again from
# the delivery pallets outside the safety barrier (in Gazebo the simulation
# does it for them once they confirm, or by itself with auto_move).
TRAY_X = -0.42               # m: centre line of the tray's bricks behind the arm axis
TRAY_LINE = 2                # bricks end to end across the robot (along y at heading 0)
TRAY_LAYERS = 6
TRAY_END_GAP = 0.01          # between the bricks of a line
TRAY_TOP = 0.24              # m: top of the tray board above the ground
TRAY_EDGE = 0.03             # m: board beyond the bricks
TRAY_YAW = math.pi / 2       # the bricks lie across the robot
DEPOT_Y = -6.2               # m: the delivery pallets, outside the barrier's entrance
DEPOT_X0 = -3.2              # m: the first delivery pallet's centre
DEPOT_DX = 0.85              # m: pallet to pallet
DEPOT_PALLETS = 9            # at most (PALLET_MAX_LAYERS full layers each)
PALLET_HEIGHT = 0.10         # top of the pallet boards above the ground
PALLET_LINE = 3              # whole bricks end to end in one line
PALLET_LINES = 4             # lines per layer
PALLET_END_GAP = 0.01        # between bricks in a line
PALLET_PITCH = 0.15          # line to line, centre to centre
PALLET_EDGE = 0.04           # pallet board beyond the outer bricks
PALLET_MAX_LAYERS = 8        # a full pallet: 8 layers, 96 whole bricks, top 0.63 m
PALLET_LINE_LENGTH = PALLET_LINE * BRICK_LENGTH + (PALLET_LINE - 1) * PALLET_END_GAP
PALLET_LENGTH = PALLET_LINE_LENGTH + 2 * PALLET_EDGE
PALLET_WIDTH = (PALLET_LINES - 1) * PALLET_PITCH + BRICK_WIDTH + 2 * PALLET_EDGE
PALLET_MIN_RADIUS = 0.42     # no part of a pallet closer than this to the base axis
PALLET_GAP = 0.15            # free ground between pallets, and to the structure
MAX_PALLETS = 3              # whole-brick pallets tried before giving up

# Brick heap (supply_style 'pile'): the whole bricks lie stacked in a low,
# compact hill, each layer turned 90 deg to the one below (as bricks are
# stacked by hand on site), every brick a little off line and off square.
# Every brick rests flat on two or more bricks below it (a tilted brick can't
# be gripped by a two-finger gripper) and leaves room for the open fingers
# beside it. The bricks this build uses are the top of the hill; the rest of
# it is stock. Half bricks and cut pieces lie flat in a small group beside it.
HEAP_SEED = 7                # the same heap every run for the same structure
HEAP_PITCH = 0.16            # row to row, centre to centre (6 cm free for the fingers)
HEAP_END_GAP = 0.02          # between two bricks end to end in a row
HEAP_INSET = 0.02            # a layer stays this far inside the edge of the one below
HEAP_JITTER = 0.012          # m: how far a brick may lie off its neat spot
HEAP_TURN = math.radians(6)  # and how far it may be turned
HEAP_LAYER_SHIFT = 0.015     # m: how far a whole layer may sit off centre
HEAP_SUPPORT = 0.03          # m: a brick's centre stays this far inside what holds it up
HEAP_FINGER_ROOM = 0.004     # m: free space round the open fingers beyond FINGER_MARGIN
HEAP_EXTRA = 0.25            # the heap holds at least this share more than the build uses
HEAP_MIN_EXTRA = 4           # and at least this many more
HEAP_MAX_LAYERS = 7
HEAP_CLEAR = 0.15            # free ground between the heap and the structure
HEAP_MIN_RADIUS = 0.42       # no part of the heap closer than this to the base axis
HEAP_REACH_MARGIN = 0.08     # m: every brick in use stays this far inside the reach
HEAP_SPAWN_GAP = 0.0005      # bricks are put into Gazebo this far above the layer below


SHAPE_ALIASES = {'square': 'box', 'ring': 'circle', 'wall': 'straight', 'house': 'room'}


def brick_type(spec=None):
    """A BrickType from a key ('uk', 'us', ...), a BrickType, or a custom
    size 'custom:LxWxH[:J]' in millimetres (e.g. 'custom:215x102.5x65:10')."""
    if spec is None or spec == '':
        return BRICK
    if isinstance(spec, BrickType):
        return spec
    text = str(spec).strip().lower()
    if text in BRICK_TYPES:
        return BRICK_TYPES[text]
    if text.startswith('custom'):
        try:
            body = text.split(':', 1)[1]
            parts = body.split(':')
            l, w, h = (float(v) / 1000 for v in parts[0].split('x'))
            j = float(parts[1]) / 1000 if len(parts) > 1 else 0.010
        except (IndexError, ValueError):
            raise LayoutError(f'brick size {spec!r}: write it as custom:LxWxH:J in mm, '
                              f'e.g. custom:215x102.5x65:10') from None
        for name, v in (('length', l), ('width', w), ('height', h), ('joint', j)):
            lo, hi = CUSTOM_LIMITS[name]
            if not lo - 1e-9 <= v <= hi + 1e-9:
                raise LayoutError(f'brick {name} must be {lo * 1000:g}-{hi * 1000:g} mm '
                                  f'(got {v * 1000:g} mm)')
        if w > l / 2 + 0.03:
            raise LayoutError('a brick must be about twice as long as it is wide')
        return BrickType(f'custom:{l * 1000:g}x{w * 1000:g}x{h * 1000:g}:{j * 1000:g}',
                         'Custom brick', l, w, h, j)
    raise LayoutError(f'unknown brick type {spec!r}: use one of '
                      f'{", ".join(BRICK_TYPES)} or custom:LxWxH:J (mm)')


def set_brick(spec=None):
    """Use this brick size from now on (in this process): every size, gap
    and supply spacing that depends on the brick is worked out again."""
    bt = brick_type(spec)
    g = globals()
    if bt == g.get('BRICK') and g.get('_BRICK_SET'):
        return bt
    L, W, H, J = bt.length, bt.width, bt.height, bt.joint
    g.update(
        BRICK=bt, _BRICK_SET=True, BRICK_LENGTH=L, BRICK_WIDTH=W, BRICK_HEIGHT=H,
        BRICK_MASS=bt.mass, BRICK_FRICTION=bt.friction, JOINT_GAP=J,
        HALF_LENGTH=(L - J) / 2,
        MIN_PIECE=min(0.06, (L - J) / 2 - 0.005),
        MAX_STEP=L / 4, ARCH_CLOSE=L - 2 * 0.05,
        MIN_SUPPLY_SPACING=L + 0.02,
        # open fingers: inner face 2 cm outside the brick's side
        FINGER_OPEN=round(W / 2 + 0.02, 4),
        PALLET_PITCH=round(W + 0.05, 4),
        HEAP_PITCH=round(W + 0.06, 4),
        # a full pallet stays under 0.66 m, a heap under 0.47 m (HOME clears both)
        PALLET_MAX_LAYERS=max(3, min(8, int(0.535 / H + 1e-9))),
        HEAP_MAX_LAYERS=max(3, min(7, int(0.47 / H + 1e-9))),
    )
    g['PALLET_LINE_LENGTH'] = PALLET_LINE * L + (PALLET_LINE - 1) * PALLET_END_GAP
    g['PALLET_LENGTH'] = g['PALLET_LINE_LENGTH'] + 2 * PALLET_EDGE
    g['PALLET_WIDTH'] = (PALLET_LINES - 1) * g['PALLET_PITCH'] + W + 2 * PALLET_EDGE
    for f in (heap_bricks, heap_size):
        f.cache_clear()
    _REACH_CACHE.clear()
    for hook in _BRICK_HOOKS:
        hook()
    return bt


_BRICK_HOOKS = []    # other modules' refresh functions (route.py)


class LayoutError(ValueError):
    """The requested structure cannot be built by this arm."""


class ReachError(LayoutError):
    """The structure can't be built *where it is*: a piece is out of the
    arm's reach, too close to the base, or there's no room for the supply.
    Moving it (see fit()) may help; other LayoutErrors need other inputs."""


class PileRoomError(ReachError):
    """No room for a heap of this many bricks within reach. fit() still
    tries other places, but skips the (slow) search for a smaller size."""


@dataclass(frozen=True)
class Slot:
    x: float
    y: float
    z: float       # brick centre when resting in place
    yaw: float     # heading of the brick's long side (rad)
    course: int    # 0 = bottom course
    column: int    # position in the course, in build order
    length: float = 0.0   # 0 = a whole brick; shorter for a half brick or cut piece

    def __post_init__(self):
        if not self.length:
            object.__setattr__(self, 'length', BRICK_LENGTH)

    @property
    def is_half(self):
        return self.length < BRICK_LENGTH - 1e-9


@dataclass(frozen=True)
class SupplyZone:
    """One supply area: a rows x columns grid of spots for one kind of piece."""
    name: str        # 'full' (whole bricks) or 'half' (half bricks and cut pieces)
    columns: int
    rows: int
    cells: tuple     # (x, y) of every grid cell, row by row (the last row may be part-used)
    bricks: tuple    # brick numbers, in cell order

    @property
    def used(self):
        return self.cells[:len(self.bricks)]


@dataclass(frozen=True)
class Pallet:
    """One pallet of supply bricks, stacked in layers."""
    name: str        # 'full' (whole bricks) or 'half' (half bricks and cut pieces)
    x: float         # centre of the pallet on the ground
    y: float
    yaw: float       # heading of the brick lines (rad)
    layers: int
    bricks: tuple    # brick numbers, top layer first
    spots: tuple     # (x, y, z) of each brick in `bricks`, z = brick centre
    stock: tuple = ()  # (x, y, z) of the bricks under them that this build doesn't use

    @property
    def top(self):
        """Height of the top of the stack."""
        return PALLET_HEIGHT + self.layers * BRICK_HEIGHT

    def corners(self, grow=0.0):
        return rect_corners(self.x, self.y, self.yaw, PALLET_LENGTH, PALLET_WIDTH, grow)


@dataclass(frozen=True)
class Layout:
    columns: int
    rows: int
    wall_x: float
    wall_y: float
    wall_yaw: float           # rad
    bond: str                 # 'running' or 'stack'
    slots: tuple              # Slot, in build order
    supply: tuple             # (x, y) per supply brick; brick n is supply[n - 1]
    travel_z: float           # grip-point height for all swings
    shape: str = DEFAULT_SHAPE
    depth: int = 0            # rectangle / box: bricks along the short sides
    radius: float = 0.0       # curve: bend radius; circle: ring radius (m)
    piece_lengths: tuple = ()  # length of each supply brick (empty = slot lengths)
    supply_spacing: float = SUPPLY_PITCH
    opening: int = 0          # arch: opening at the bottom, in bricks
    step: float = 0.0         # arch: step per course (m)
    zones: tuple = ()         # SupplyZone: the full-brick area, then the half-brick area
    supply_style: str = 'grid'
    pallets: tuple = ()       # Pallet: whole-brick pallets, then the half/cut pallet
    supply_z: tuple = ()      # brick-centre height per supply brick (empty = on the ground)
    supply_yaw: tuple = ()    # heading per supply brick (empty = 0)
    drop_spot: tuple = ()     # (x, y) clear ground for the 'drop' test (pallet / pile)
    pile_centre: tuple = ()   # (x, y) middle of a loose pile (pile style)
    pile_heaps: tuple = ()    # (x, y) of every heap the pile was dropped in (pile style)
    robot_side: str = DEFAULT_ROBOT_SIDE  # circle: robot 'inside' or 'outside' the ring
    stock: tuple = ()         # (x, y, z, yaw, length): bricks delivered but not used
    heap_layers: int = 0      # pile style: layers in the heap
    door: int = 0             # room: door width in bricks
    brick: str = ''           # brick type key (BRICK_TYPES or custom:...)
    points: tuple = ()        # custom: wall centre-line corner points (x, y)
    closed: bool = True       # custom: the last point joins the first
    door_wall: int = 0        # custom: the wall with the doorway (1 = point 1 to 2)
    doors: tuple = ()         # custom: every doorway (wall no., bricks wide, centre m or -1)
    plan: str = ''            # custom: the text plan it was drawn from (plan_encode), if any
    stations: tuple = ((0.0, 0.0),)  # mobile base: where it stands, in order
    station_paths: tuple = ((),)     # waypoints to drive to each station from the last
    slot_station: tuple = ()  # station index per slot (empty = all from station 0)
    supply_station: tuple = ()  # station index per supply brick (empty = station 0)
    tray: tuple = ()          # version 13 (supply 'tray'): bricks on the robot's tray at the
    #                           start, bottom spot first (tray_cells order); the rest wait
    #                           on the delivery pallets

    def station_of_slot(self, i):
        return self.slot_station[i] if self.slot_station else 0

    def station_of_supply(self, n):
        return self.supply_station[n - 1] if self.supply_station else 0

    def shifted(self, dx, dy):
        """The same layout seen from a base that has moved by (dx, dy): every
        position moved by (-dx, -dy), so the base is at the origin again."""
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return self

        def pt(p):
            return (round(p[0] - dx, 4), round(p[1] - dy, 4)) + tuple(p[2:])
        return replace(
            self, wall_x=self.wall_x - dx, wall_y=self.wall_y - dy,
            slots=tuple(replace(t, x=t.x - dx, y=t.y - dy) for t in self.slots),
            supply=tuple(pt(p) for p in self.supply),
            zones=tuple(replace(z, cells=tuple(pt(c) for c in z.cells)) for z in self.zones),
            pallets=tuple(replace(q, x=q.x - dx, y=q.y - dy, spots=tuple(pt(c) for c in q.spots),
                                  stock=tuple(pt(c) for c in q.stock)) for q in self.pallets),
            drop_spot=pt(self.drop_spot) if self.drop_spot else (),
            pile_centre=pt(self.pile_centre) if self.pile_centre else (),
            pile_heaps=tuple(pt(h) for h in self.pile_heaps),
            stock=tuple(pt(b) for b in self.stock),
            points=tuple(pt(p) for p in self.points),
            stations=tuple(pt(p) for p in self.stations),
            station_paths=tuple(tuple(pt(q) for q in path) for path in self.station_paths))

    def supply_height(self, n):
        """Height of supply brick n's centre where it waits."""
        return self.supply_z[n - 1] if self.supply_z else resting_height(0)

    def supply_heading(self, n):
        return self.supply_yaw[n - 1] if self.supply_yaw else 0.0

    def supply_pose(self, n):
        """(x, y, z, yaw) where supply brick n waits."""
        x, y = self.supply[n - 1]
        return x, y, self.supply_height(n), self.supply_heading(n)

    def pallet_of(self, n):
        return next((p for p in self.pallets if n in p.bricks), None)

    @property
    def full_count(self):
        """Whole bricks laid in the structure (spares not counted)."""
        return sum(1 for s in self.slots if piece_kind(s.length) == 'full')

    @property
    def half_count(self):
        return sum(1 for s in self.slots if piece_kind(s.length) == 'half')

    @property
    def cut_count(self):
        return sum(1 for s in self.slots if piece_kind(s.length) == 'cut')

    def zone(self, name):
        return next((z for z in self.zones if z.name == name), None)

    @property
    def count(self):
        """Number of pieces to lay (a half brick counts as one piece)."""
        return len(self.slots)

    @property
    def supply_count(self):
        """Bricks in the supply: one per piece plus the spares."""
        return len(self.supply)

    @property
    def spares(self):
        return self.supply_count - self.count

    def piece_length(self, n):
        """Length of supply brick n (1-based)."""
        if self.piece_lengths:
            return self.piece_lengths[n - 1]
        return self.slots[n - 1].length

    @property
    def bricks_used(self):
        """Whole bricks of material: pieces count by their length."""
        total = 0.0
        for s in self.slots:
            total += 1.0 if not s.is_half else (
                0.5 if abs(s.length - HALF_LENGTH) < 1e-6 else s.length / BRICK_LENGTH)
        return round(total * 2) / 2   # in half bricks

    @property
    def wall_length(self):
        return run_length(self.columns)

    @property
    def wall_height(self):
        return self.rows * BRICK_HEIGHT


def resting_height(course):
    """Height of a brick centre in the given course (0 = on the ground)."""
    return BRICK_HEIGHT * course + BRICK_HEIGHT / 2


def run_length(bricks):
    """Length of a straight run of whole bricks with joints between."""
    return bricks * BRICK_LENGTH + (bricks - 1) * JOINT_GAP


def course_pieces(columns, shifted):
    """(centre offset along the wall, length) of each piece in one course.

    A plain course is `columns` whole bricks. A shifted course starts and ends
    with a half brick, with columns - 1 whole bricks between, so the joints
    fall over the middle of the bricks below and both ends stay flush.
    """
    lengths = ([HALF_LENGTH] + [BRICK_LENGTH] * (columns - 1) + [HALF_LENGTH]
               if shifted else [BRICK_LENGTH] * columns)
    return _lay_out(lengths, run_length(columns))


def _lay_out(lengths, total):
    """Centre offsets of pieces laid end to end with JOINT_GAP between,
    centred on 0 across `total`."""
    pieces = []
    left = -total / 2
    for length in lengths:
        pieces.append((left + length / 2, length))
        left += length + JOINT_GAP
    return pieces


def fill_run(total):
    """Piece lengths that fill a straight run of `total` metres.

    Whole bricks if they fit exactly; otherwise whole bricks in the middle
    and two equal cut pieces at the ends (like the half bricks at a real
    corner), or one cut piece in the middle if the end pieces would be too
    short to pick up.
    """
    if total < MIN_PIECE - 1e-9:
        return []
    n = int((total + JOINT_GAP) / (BRICK_LENGTH + JOINT_GAP) + 1e-9)
    if n >= 1 and abs(run_length(n) - total) < 1e-6:
        return [BRICK_LENGTH] * n
    if n == 0:
        return [total]
    # n - 1 whole bricks and two equal end pieces (n + 1 pieces, n gaps).
    end = (total - n * JOINT_GAP - (n - 1) * BRICK_LENGTH) / 2
    if MIN_PIECE - 1e-9 <= end <= BRICK_LENGTH:
        return [end] + [BRICK_LENGTH] * (n - 1) + [end]
    # n whole bricks and one cut piece in the middle.
    cut = total - n * (BRICK_LENGTH + JOINT_GAP)
    if cut >= MIN_PIECE - 1e-9:
        return [BRICK_LENGTH] * (n // 2) + [cut] + [BRICK_LENGTH] * (n - n // 2)
    # Fall back: stretch the joints a little.
    return [BRICK_LENGTH] * n


def _rot(u, v, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return u * c - v * s, u * s + v * c


# ---------------------------------------------------------------- shapes

def wall_slots(columns, rows, x, y, yaw, bond=DEFAULT_BOND):
    """Slots for a straight wall centred on (x, y), course by course."""
    if bond not in BONDS:
        raise LayoutError(f'wall_bond must be one of {", ".join(BONDS)}')
    ux, uy = math.cos(yaw), math.sin(yaw)
    slots = []
    for course in range(rows):
        shifted = bond == 'running' and course % 2 == 1
        for col, (offset, length) in enumerate(course_pieces(columns, shifted)):
            slots.append(Slot(x + offset * ux, y + offset * uy,
                              resting_height(course), yaw, course, col, length))
    return slots


def curve_slots(columns, rows, x, y, yaw, radius, bond=DEFAULT_BOND):
    """An arc `columns` bricks long whose middle is at (x, y), heading `yaw`
    there. radius > 0 bends round the robot base, < 0 bends away from it.

    Bricks are straight, so they touch on the inside of the bend (with the
    normal joint) and open up into wedge-shaped joints on the outside, like a
    real curved wall."""
    if abs(radius) < MIN_CURVE_RADIUS:
        raise LayoutError(f'wall_radius must be at least {MIN_CURVE_RADIUS} m '
                          f'(or -{MIN_CURVE_RADIUS} m)')
    # Unit normal of the wall pointing towards the robot base.
    nx, ny = -math.sin(yaw), math.cos(yaw)
    if nx * -x + ny * -y < 0:
        nx, ny = -nx, -ny
    if radius < 0:
        nx, ny = -nx, -ny
    rho = abs(radius)
    cx, cy = x + rho * nx, y + rho * ny          # centre of the bend
    k = 1.0 / (rho - BRICK_WIDTH / 2)            # rad per metre on the inner face
    if run_length(columns) * k > math.radians(300):
        raise LayoutError('this curve is almost a full ring; use wall_shape:=circle '
                          'or a bigger wall_radius')
    # Which way round is "along the wall": +tangent must match +yaw.
    tx, ty = math.cos(yaw), math.sin(yaw)
    sign = 1.0 if ny * tx - nx * ty >= 0 else -1.0
    slots = []
    for course in range(rows):
        shifted = bond == 'running' and course % 2 == 1
        for col, (offset, length) in enumerate(course_pieces(columns, shifted)):
            a = sign * offset * k
            ox, oy = _rot(-nx * rho, -ny * rho, a)
            slots.append(Slot(cx + ox, cy + oy, resting_height(course), yaw + a,
                              course, col, length))
    return slots, radius


def circle_slots(columns, rows, x, y, bond=DEFAULT_BOND):
    """A closed ring of `columns` whole bricks per course around (x, y).
    The radius is set so neighbouring bricks touch (with a joint) on the
    inside of the ring; a running bond turns every second course by half a
    brick."""
    if columns < 6:
        raise LayoutError('a circle needs at least 6 bricks per course')
    rho = BRICK_WIDTH / 2 + columns * (BRICK_LENGTH + JOINT_GAP) / (2 * math.pi)
    step = 2 * math.pi / columns
    slots = []
    for course in range(rows):
        off = step / 2 if (bond == 'running' and course % 2 == 1) else 0.0
        for col in range(columns):
            a = col * step + off
            slots.append(Slot(x + rho * math.cos(a), y + rho * math.sin(a),
                              resting_height(course), a + math.pi / 2, course, col))
    return slots, rho


def fill_jamb(total, shifted):
    """Piece lengths for one side of a doorway, from the jamb out to the
    corner: a half brick first on shifted courses (so the joints above each
    other are half a brick apart, like a real door jamb), whole bricks, and a
    cut piece at the corner end."""
    pieces, left = [], total
    if shifted and left >= HALF_LENGTH - 1e-9:
        pieces.append(HALF_LENGTH)
        left -= HALF_LENGTH + JOINT_GAP
    while left >= BRICK_LENGTH - 1e-9:
        pieces.append(BRICK_LENGTH)
        left -= BRICK_LENGTH + JOINT_GAP
    if left > 1e-6:
        if left >= MIN_PIECE - 1e-9:
            pieces.append(left)
        elif pieces:
            both = pieces.pop() + left + JOINT_GAP
            if both <= BRICK_LENGTH + 1e-9:
                pieces.append(both)
            else:
                half = (both - JOINT_GAP) / 2
                pieces += [half, half]
    return pieces


def door_width(door):
    """Width of a doorway `door` bricks wide (m)."""
    return run_length(door) + 2 * JOINT_GAP if door else 0.0


def box_slots(columns, depth, rows, x, y, yaw, bond=DEFAULT_BOND, door=0):
    """A closed rectangle `columns` bricks long and `depth` bricks deep
    (outside sizes), centred on (x, y). Corners are bonded like real
    brickwork: on even courses the long sides run the full length and the
    short sides fit between them; on odd courses it's the other way round, so
    every corner overlaps the one below. In each course the full-length sides
    are laid first.

    door > 0 (a room): a doorway `door` bricks wide in the middle of the
    front side (the -y side at heading 0: the side facing the robot when the
    room stands in front of it), open to the top, with bonded jambs.

    With the stack bond every piece is a whole brick: the long sides are
    `columns` bricks and the short sides `depth` whole bricks fitted between
    them (so the outside depth is depth bricks + 2 brick widths), with the
    same butt-jointed corners on every course."""
    if bond == 'stack':
        return _stack_box_slots(columns, depth, rows, x, y, yaw)
    if columns < 2 or depth < 2:
        raise LayoutError('a box or rectangle needs at least 2 bricks a side')
    lx, ly = run_length(columns), run_length(depth)
    w, g = BRICK_WIDTH, JOINT_GAP
    slots = []
    for course in range(rows):
        z = resting_height(course)
        long_full = course % 2 == 0
        # (run centre u, v in the box frame, direction, run length)
        # Full-length runs are laid first and the runs between them last, so
        # the open fingers never come down on a corner piece.
        front = (0.0, -(ly - w) / 2, 0.0)
        right = ((lx - w) / 2, 0.0, math.pi / 2)
        back = (0.0, (ly - w) / 2, math.pi)
        left = (-(lx - w) / 2, 0.0, -math.pi / 2)
        if long_full:
            runs = [front + (lx,), back + (lx,),
                    right + (ly - 2 * w - 2 * g,), left + (ly - 2 * w - 2 * g,)]
        else:
            runs = [right + (ly,), left + (ly,),
                    front + (lx - 2 * w - 2 * g,), back + (lx - 2 * w - 2 * g,)]
        col = 0
        for ru, rv, direction, total in runs:
            if door and direction == 0.0:          # the front side: two runs and a doorway
                gap = door_width(door)
                side = (total - gap) / 2
                pieces = []
                for sign in (-1, 1):
                    edge = sign * gap / 2
                    for length in fill_jamb(side, course % 2 == 1):
                        pieces.append((edge + sign * length / 2, length))
                        edge += sign * (length + JOINT_GAP)
            else:
                pieces = _lay_out(fill_run(total), total)
            for offset, length in pieces:
                du, dv = _rot(offset, 0.0, direction)
                px, py = _rot(ru + du, rv + dv, yaw)
                slots.append(Slot(x + px, y + py, z, yaw + direction, course, col, length))
                col += 1
    return slots


def _stack_box_slots(columns, depth, rows, x, y, yaw):
    if columns < 1 or depth < 1:
        raise LayoutError('a box or rectangle needs at least 1 brick a side')
    w, g = BRICK_WIDTH, JOINT_GAP
    lx = run_length(columns)
    ly_inner = run_length(depth)
    ly = ly_inner + 2 * (w + g)
    runs = [(0.0, -(ly - w) / 2, 0.0, lx), (0.0, (ly - w) / 2, math.pi, lx),
            ((lx - w) / 2, 0.0, math.pi / 2, ly_inner),
            (-(lx - w) / 2, 0.0, -math.pi / 2, ly_inner)]
    slots = []
    for course in range(rows):
        col = 0
        for ru, rv, direction, total in runs:
            for offset, length in _lay_out([BRICK_LENGTH] * round(
                    (total + g) / (BRICK_LENGTH + g)), total):
                du, dv = _rot(offset, 0.0, direction)
                px, py = _rot(ru + du, rv + dv, yaw)
                slots.append(Slot(x + px, y + py, resting_height(course), yaw + direction,
                                  course, col, length))
                col += 1
    return slots


def fill_from_opening(total, shifted):
    """Piece lengths for one side of an arch course, from the opening edge
    out to the flush wall end: a whole brick at the opening (it overhangs the
    course below, so it must be long enough to hold), a half brick next on
    shifted courses (so joints don't line up), whole bricks, and a cut piece
    at the wall end."""
    pieces, left = [], total
    first = [BRICK_LENGTH] + ([HALF_LENGTH] if shifted else [])
    for length in first:
        if left >= length - 1e-9:
            pieces.append(length)
            left -= length + JOINT_GAP
    while left >= BRICK_LENGTH - 1e-9:
        pieces.append(BRICK_LENGTH)
        left -= BRICK_LENGTH + JOINT_GAP
    if left > 1e-6:
        if left >= MIN_PIECE - 1e-9:
            pieces.append(left)
        elif len(pieces) > 1:
            # Too short to pick up: share it with the last piece.
            both = pieces.pop() + left + JOINT_GAP
            if both <= BRICK_LENGTH + 1e-9:
                pieces.append(both)
            else:
                half = (both - JOINT_GAP) / 2
                pieces += [half, half]
        else:
            pieces[-1] += left + JOINT_GAP
    return pieces


def arch_slots(columns, rows, x, y, yaw, opening, step, bond=DEFAULT_BOND):
    """A straight wall `columns` bricks wide, seen from the front, with a
    stepped (corbelled) arch opening in the middle.

    The opening is `opening` bricks wide at the bottom. Every course steps in
    by `step` on both sides; once the gap is small enough (ARCH_CLOSE) the
    course runs straight across and closes the arch, and the courses above
    are plain wall. All bricks lie flat, like a straight wall, and the wall
    on each side of the opening holds the overhanging bricks down."""
    if not 1 <= opening <= columns - 2:
        raise LayoutError('the arch opening must be at least 1 brick, and at least '
                          '1 whole brick of wall must stay on each side of it')
    if not 0.01 <= step <= MAX_STEP + 1e-9:
        raise LayoutError(f'the arch step must be from 0.01 to {MAX_STEP:.3f} m per '
                          f'course; more overhang needs mortar')
    total = run_length(columns)
    gap0 = run_length(opening) + 2 * JOINT_GAP
    ux, uy = math.cos(yaw), math.sin(yaw)
    slots = []
    closed = False
    for course in range(rows):
        shifted = bond == 'running' and course % 2 == 1
        gap = gap0 - 2 * step * course
        if closed or gap <= ARCH_CLOSE:
            # Closing course (and all above): plain wall straight across.
            # The two middle pieces meet (or one bridges) over the last gap;
            # a single centred key brick was tried and overloads the corbel
            # tips (load_problem), so the closure stays as plain wall.
            closed = True
            pieces = course_pieces(columns, shifted)
        else:
            side = (total - gap) / 2
            edge, left_side = -gap / 2, []
            for length in fill_from_opening(side, shifted):   # opening outwards
                left_side.append((edge - length / 2, length))
                edge -= length + JOINT_GAP
            left_side.reverse()                                # wall end first
            pieces = left_side + [(-u, length) for u, length in left_side]
        # Lay every course from both wall ends inwards (outermost piece
        # first), so tails are weighed down before anything goes over the
        # opening, and the closing bricks over the middle go on last.
        pieces = sorted(pieces, key=lambda p: -abs(p[0]))
        for col, (offset, length) in enumerate(pieces):
            slots.append(Slot(x + offset * ux, y + offset * uy, resting_height(course),
                              yaw, course, col, length))
    if not closed:
        need = next(c for c in range(1, 100) if gap0 - 2 * step * c <= ARCH_CLOSE) + 1
        raise LayoutError(f'the arch does not close in {rows} courses; it needs at '
                          f'least {need} (or a narrower opening / bigger step)')
    return slots


# ---------------------------------------------------------------- custom shape

# A custom shape is drawn as a path of wall centre lines: corner points on
# the ground, every corner a right angle (as a house plan is). `closed` joins
# the last point back to the first (a house); open, the path has two free
# ends (an L or U wall). It is built course by course with the corners
# bonded the way a bricklayer does it: at every corner one wall runs through
# to the outside face and the other butts against it, and the next course
# swaps them, so each corner ties the two walls together and every course
# sits half a brick off the one below. With a brick whose width + joint is
# half its length + joint (all the BRICK_TYPES but 'v9') this needs only
# whole bricks: a half brick goes only where it is useful and correct, at a
# free end (a stopped end) or beside a doorway (a jamb), or once a course in
# a wall whose length isn't a whole number of bricks.
CUSTOM_MAX_POINTS = 22       # version 13: was 16
DEFAULT_CUSTOM_POINTS = ''   # '' = default_custom_points(): a small house for the brick in use
CUSTOM_HOUSE = (7.5, 5.5)    # default house: wall centre lines in bricks (+ joints)
CUSTOM_HOUSE_Y = 1.75        # and the middle of its front-to-back depth
DEFAULT_CUSTOM_ROWS = 3
DEFAULT_DOOR_WALL = 1        # custom: which wall (1 = from point 1 to point 2) has the door


def default_custom_points():
    """A small house for the brick in use: 7.5 x 5.5 bricks between wall
    centre lines (so its corners bond with whole bricks), its front wall
    facing the robot. Its back corners are beyond the arm's reach from where
    the robot starts, so it is built from more than one place."""
    m = BRICK_LENGTH + JOINT_GAP
    hx, hy = CUSTOM_HOUSE[0] * m / 2, CUSTOM_HOUSE[1] * m / 2
    y0 = CUSTOM_HOUSE_Y
    return points_text([(round(-hx, 4), round(y0 - hy, 4)), (round(hx, 4), round(y0 - hy, 4)),
                        (round(hx, 4), round(y0 + hy, 4)), (round(-hx, 4), round(y0 + hy, 4))])


def parse_points(points):
    """[(x, y), ...] from 'x,y; x,y; ...' or a sequence of pairs."""
    if isinstance(points, str):
        out = []
        for part in points.replace('\n', ';').split(';'):
            part = part.strip().strip('()')
            if not part:
                continue
            try:
                x, y = (float(v) for v in part.replace(' ', ',').split(',') if v != '')
            except ValueError:
                raise LayoutError(f'custom points: {part!r} is not "x,y" in metres') from None
            out.append((x, y))
        return out
    return [(float(x), float(y)) for x, y in points]


def points_text(points):
    return '; '.join(f'{x:g},{y:g}' for x, y in points)


def custom_grid():
    """Corner points are kept on this grid (m): half a brick + joint, so
    every wall is a whole number of half bricks long."""
    return (BRICK_LENGTH + JOINT_GAP) / 2


def custom_geometry(points, closed=True):
    """The corner points snapped to custom_grid() (from the first point) and
    checked: at least 2 (open) or 4 (closed) corners, every wall along x or
    y, every corner a right angle, no wall shorter than a brick, no walls
    crossing. Returns the points as a tuple."""
    pts = parse_points(points or default_custom_points())
    if len(pts) > CUSTOM_MAX_POINTS:
        raise LayoutError(f'a custom shape can have at most {CUSTOM_MAX_POINTS} corners')
    g = custom_grid()
    x0, y0 = pts[0]
    snapped = []
    for x, y in pts:
        p = (round(x0 + round((x - x0) / g) * g, 4), round(y0 + round((y - y0) / g) * g, 4))
        if not snapped or math.dist(p, snapped[-1]) > 1e-6:
            snapped.append(p)
    if closed and len(snapped) > 1 and math.dist(snapped[0], snapped[-1]) < 1e-6:
        snapped.pop()
    # Merge points in the middle of a straight run.
    changed = True
    while changed and len(snapped) > 2:
        changed = False
        n = len(snapped)
        for k in range(n):
            if not closed and k in (0, n - 1):
                continue
            a, b, c = snapped[k - 1], snapped[k], snapped[(k + 1) % n]
            cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
            dot = (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])
            if abs(cross) < 1e-9 and dot > 0:
                snapped.pop(k)
                changed = True
                break
    need = 4 if closed else 2
    if len(snapped) < need:
        raise LayoutError(f'a {"closed" if closed else "open"} custom shape needs at least '
                          f'{need} different corner points')
    segs = list(zip(snapped, snapped[1:] + (snapped[:1] if closed else [])))
    for i, (a, b) in enumerate(segs):
        dx, dy = b[0] - a[0], b[1] - a[1]
        if abs(dx) > 1e-6 and abs(dy) > 1e-6:
            raise LayoutError(f'wall {i + 1} (from {a} to {b}) is not along x or y: every wall '
                              f'of a custom shape runs along x or y, with square corners')
        if math.hypot(dx, dy) < BRICK_LENGTH + JOINT_GAP - 1e-6:
            raise LayoutError(f'wall {i + 1} is shorter than one brick')
    for i in range(len(segs)):
        if not closed and i == 0:
            continue
        (a, b), (c, d) = segs[i - 1], segs[i]
        dot = (b[0] - a[0]) * (d[0] - c[0]) + (b[1] - a[1]) * (d[1] - c[1])
        if dot < -1e-9:
            raise LayoutError(f'wall {i + 1} doubles back on wall {i}')
    if closed and len(segs) % 2:
        raise LayoutError('a closed custom shape needs an even number of walls')
    # No two walls that don't meet at a corner may come close to each other.
    clear = BRICK_WIDTH + 0.2
    for i, (a, b) in enumerate(segs):
        for k in range(i + 1, len(segs)):
            if k == i + 1 or (closed and i == 0 and k == len(segs) - 1):
                continue
            c, d = segs[k]
            if _segment_distance(a, b, c, d) < clear:
                raise LayoutError(f'walls {i + 1} and {k + 1} cross or come closer than '
                                  f'{clear:.2f} m')
    return tuple(snapped)


def _segment_distance(a, b, c, d):
    """Shortest distance between two axis-aligned segments ab and cd."""
    def box(p, q):
        return min(p[0], q[0]), max(p[0], q[0]), min(p[1], q[1]), max(p[1], q[1])
    ax0, ax1, ay0, ay1 = box(a, b)
    cx0, cx1, cy0, cy1 = box(c, d)
    gx = max(0.0, cx0 - ax1, ax0 - cx1)
    gy = max(0.0, cy0 - ay1, ay0 - cy1)
    return math.hypot(gx, gy)


def inside_polygon(px, py, poly):
    return _inside(px, py, list(poly))


def _module_pieces(lo, hi, lo_end, hi_end, course):
    """(centre, length) of the pieces filling [lo, hi] along a wall: whole
    bricks and at most two half bricks, set so the joints are half a brick
    off the course below. lo_end / hi_end say what the run meets: 'corner'
    (it runs through or butts, which already moves it half a brick each
    course), 'free' (a stopped end) or 'jamb' (a doorway). Between a corner
    and a free end or jamb, the odd half brick goes at the free end or jamb;
    between two corners, near the middle (moved one brick every second
    course); between two free ends or jambs, every second course starts with
    a half brick, as a straight garden wall does."""
    m = BRICK_LENGTH + JOINT_GAP
    k = (hi - lo + JOINT_GAP) / m
    n = int(k + 1e-6)
    frac = k - n
    if not (frac < 0.02 or abs(frac - 0.5) < 0.02):
        lengths = fill_run(hi - lo)                 # off the brick grid: cut pieces
    else:
        halves = 1 if frac > 0.25 else 0
        if lo_end == 'corner' or hi_end == 'corner':
            lengths = [BRICK_LENGTH] * n
            if halves:
                if lo_end == 'corner' and hi_end == 'corner':
                    lengths.insert(min(n, n // 2 + course % 2), HALF_LENGTH)
                elif lo_end == 'corner':
                    lengths.append(HALF_LENGTH)
                else:
                    lengths.insert(0, HALF_LENGTH)
        elif course % 2 == 0:
            lengths = [BRICK_LENGTH] * n + [HALF_LENGTH] * halves
        else:
            # Start with a half brick: n - 1 whole bricks and a half at the
            # other end too if the run is a whole number of bricks.
            whole = n - 1 if not halves else n
            lengths = [HALF_LENGTH] + [BRICK_LENGTH] * whole + ([] if halves else [HALF_LENGTH])
    out, left = [], lo
    for length in lengths:
        out.append((left + length / 2, length))
        left += length + JOINT_GAP
    return out


def corner_bond(segs, closed):
    """Which wall runs through at each corner, chosen so every wall fits
    whole bricks. A wall an odd number of half bricks long fits whole bricks
    when it runs through at both its corners on one course and butts at both
    on the next; an even number, when it runs through at one corner and butts
    at the other. first[k] (corner k is where wall k starts) is the course
    parity (0 or 1) on which wall k runs through there. A closed shape with
    an odd number of odd walls can't satisfy them all: `broken` is the wall
    left with a half brick in each course (a "broken bond"), else None."""
    n = len(segs)
    g = custom_grid()
    odd = [round(math.dist(a, b) / g) % 2 == 1 for a, b in segs]
    first = [0] * n
    # Wall i: through at its start when first[i] == c, at its end when
    # first[i + 1] != c; both or neither (odd wall) <=> first[i] != first[i + 1]... see below.
    # through_lo == through_hi  <=>  (first[i] == c) == (first[i+1] != c)
    #                           <=>  first[i] != first[i+1]
    broken = None
    start = 0 if closed else 1
    for i in range(start, n - 1 if not closed else n):
        nxt = (i + 1) % n
        if closed and nxt == 0:
            if (first[i] != first[0]) != odd[i]:
                # Inconsistent round the loop: break the longest odd wall.
                broken = max((k for k in range(n) if odd[k]),
                             key=lambda k: math.dist(*segs[k]), default=n - 1)
                first = [0] * n
                for k in range(broken + 1, broken + n):
                    kk, nx = k % n, (k + 1) % n
                    if nx == (broken + 1) % n:
                        break
                    first[nx] = first[kk] ^ (1 if odd[kk] else 0)
            break
        first[nxt] = first[i] ^ (1 if odd[i] else 0)
    return first, broken


def parse_doors(doors):
    """Doorways as [(wall no., bricks wide, centre)]: centre is metres from
    the wall's first corner, or -1 for the middle. Accepts that list or the
    text "wall:bricks[:centre]; ..." (the custom_doors parameter)."""
    if not doors:
        return []
    if isinstance(doors, str):
        out = []
        for part in doors.split(';'):
            part = part.strip()
            if not part:
                continue
            f = part.split(':')
            try:
                if len(f) not in (2, 3):
                    raise ValueError
                at = float(f[2]) if len(f) == 3 and f[2].strip() else -1.0
                out.append((int(f[0]), int(f[1]), at))
            except ValueError:
                raise LayoutError(f'custom_doors: {part!r} is not "wall:bricks" or '
                                  f'"wall:bricks:centre"') from None
        doors = out
    out = []
    for wall_no, count, at in doors:
        count = _whole_number('doorway width', count, 1, MAX_COLUMNS)
        out.append((int(wall_no), count, float(at)))
    return out


def doors_text(doors):
    return '; '.join(f'{w}:{c}' + (f':{at:g}' if at >= 0 else '') for w, c, at in doors)


# -- text plans: a house drawn with characters ------------------------------
PLAN_WALL = '#'
PLAN_DOOR = 'D'
PLAN_WALL_CHARS = '#+-|=XxB'          # all read as wall
PLAN_DOOR_CHARS = 'Dd'
PLAN_EMPTY_CHARS = ' ._'
PLAN_FRONT_Y = 1.0                    # default: the front wall's centre line at y = 1 m
PLAN_EXAMPLES = {
    'Small house': ('#######\n'
                    '#     #\n'
                    '#     #\n'
                    '###DD##'),
    'House, door at the side': ('##########\n'
                                '#        #\n'
                                'D        #\n'
                                'D        #\n'
                                '#        #\n'
                                '##########'),
    'L-shaped house': ('#####\n'
                       '#   #\n'
                       '#   #####\n'
                       '#       #\n'
                       '###DD####'),
    'U-shaped house': ('####   ####\n'
                       '#  #   #  #\n'
                       '#  #####  #\n'
                       '#         #\n'
                       '####DD#####'),
    'Two doors': ('###########\n'
                  '#         #\n'
                  'D         D\n'
                  '#         #\n'
                  '#####DD####'),
    'Garden wall (open)': ('#        \n'
                           '#        \n'
                           '#########'),
}
DEFAULT_PLAN = PLAN_EXAMPLES['Small house']


class PlanError(LayoutError):
    """A text plan that can't be read; line / column (1-based) point at the
    character, when there is one."""

    def __init__(self, text, line=None, column=None):
        where = f'line {line}, column {column}: ' if line else ''
        super().__init__(f'plan {where}{text}')
        self.line, self.column = line, column


def plan_encode(text):
    """A text plan on one line, for a ROS parameter: rows joined by '/',
    spaces written as '.'."""
    return '/'.join(r.rstrip().replace(' ', '.') for r in str(text).strip('\n').split('\n'))


def plan_decode(text):
    """The text plan back from plan_encode (a plan with real line breaks is
    returned as it is)."""
    text = str(text)
    if '\n' not in text and '/' in text:
        text = text.replace('/', '\n')
    return text.replace('.', ' ')


def text_plan(text, front=(0.0, PLAN_FRONT_Y)):
    """Read a house drawn with characters, one character = one brick
    length (a brick + its joint) across and down. '#' (or + - | = X B) is
    wall, 'D' a doorway, space or '.' nothing. Walls are one character thick
    and form one outline: closed (a house) or open (a garden wall). Returns
    {'points', 'closed', 'doors', 'size'}: the corner points of the wall centre
    lines with the middle of the front (bottom) wall at `front`, the doorways
    as for custom_slots, and the size (across, deep) in characters. Raises
    PlanError saying which character is wrong."""
    rows = str(text).replace('\t', '    ').split('\n')
    while rows and not rows[0].strip():
        rows.pop(0)
    while rows and not rows[-1].strip():
        rows.pop()
    if not rows:
        raise PlanError('is empty: draw the walls with # and the doors with D')
    cells, door = set(), set()
    first_line = str(text).replace('\t', '    ').split('\n').index(rows[0]) + 1
    for r, row in enumerate(rows):
        for c, ch in enumerate(row):
            if ch in PLAN_WALL_CHARS:
                cells.add((r, c))
            elif ch in PLAN_DOOR_CHARS:
                cells.add((r, c))
                door.add((r, c))
            elif ch not in PLAN_EMPTY_CHARS:
                raise PlanError(f'{ch!r} is not a plan character (use # for wall, D for a '
                                f'door, space for nothing)', first_line + r, c + 1)
    if not cells:
        raise PlanError('has no walls: draw them with #')

    def at(cell):
        return first_line + cell[0], cell[1] + 1

    def nbrs(cell):
        r, c = cell
        return [q for q in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)) if q in cells]
    for cell in sorted(cells):
        r, c = cell
        if {(r, c + 1), (r + 1, c), (r + 1, c + 1)} <= cells:
            raise PlanError('walls are two characters thick here; draw every wall one '
                            'character thick', *at(cell))
        k = len(nbrs(cell))
        if k == 0:
            raise PlanError('a single brick on its own; join it to a wall or remove it',
                            *at(cell))
        if k > 2:
            raise PlanError('walls meet in a T or a cross here; inside walls are not built '
                            'yet, draw only the outside walls', *at(cell))
    # one connected outline
    start = min(cells)
    seen, todo = {start}, [start]
    while todo:
        for q in nbrs(todo.pop()):
            if q not in seen:
                seen.add(q)
                todo.append(q)
    if len(seen) != len(cells):
        other = min(cells - seen)
        raise PlanError('this wall is not joined to the others; draw one connected '
                        'outline', *at(other))
    ends = [q for q in cells if len(nbrs(q)) == 1]
    closed = not ends
    if not closed and len(ends) != 2:
        raise PlanError('the walls do not form one line or one closed outline')

    def straight(cell):
        n = nbrs(cell)
        return len(n) == 2 and (n[0][0] == n[1][0] or n[0][1] == n[1][1])
    if closed:
        start = min(q for q in cells if not straight(q))
    else:
        start = min(ends)
    # walk the outline, noting the corners and the cells along each wall
    path = [start]
    prev, cur = None, start
    while True:
        nxt = [q for q in nbrs(cur) if q != prev]
        if not nxt or nxt[0] == start:
            break
        prev, cur = cur, nxt[0]
        path.append(cur)
    corners = [i for i, q in enumerate(path)
               if (not closed and i in (0, len(path) - 1)) or not straight(q)]
    for i in corners:
        if path[i] in door:
            raise PlanError('a doorway can\'t be at a corner or at the end of a wall; move '
                            'the D along the wall', *at(path[i]))
    if len(corners) > CUSTOM_MAX_POINTS:
        raise PlanError(f'has {len(corners)} corners; at most {CUSTOM_MAX_POINTS} are '
                        f'supported')
    m = BRICK_LENGTH + JOINT_GAP
    rmax = max(r for r, _ in cells)
    front_cells = [c for r, c in cells if r == rmax]
    cmid = (min(front_cells) + max(front_cells)) / 2

    def xy(cell):
        r, c = cell
        return (round(front[0] + (c - cmid) * m, 4), round(front[1] + (rmax - r) * m, 4))
    points = [xy(path[i]) for i in corners]
    doors = []
    bounds = corners + ([len(path)] if closed else [])
    for w in range(len(bounds) - 1):
        lo, hi = bounds[w], bounds[w + 1]
        run = []
        for k in range(lo, hi + 1):
            cell = path[k % len(path)]
            if cell in door:
                run.append(k - lo)
            elif run:
                doors.append((w + 1, len(run), (run[0] + run[-1]) / 2 * m))
                run = []
        if run:
            doors.append((w + 1, len(run), (run[0] + run[-1]) / 2 * m))
    across = max(c for _, c in cells) - min(c for _, c in cells) + 1
    deep = rmax - min(r for r, _ in cells) + 1
    return {'points': tuple(points), 'closed': closed, 'doors': tuple(doors),
            'size': (across, deep)}


def custom_slots(points, closed, rows, bond=DEFAULT_BOND, door=0, door_wall=DEFAULT_DOOR_WALL,
                 doors=None):
    """Slots for a custom shape (see custom_geometry), course by course. In
    each course the walls that run through their corners are laid first, then
    the walls that butt against them. door > 0: a doorway `door` bricks wide
    in wall `door_wall` (1 = the wall from point 1 to point 2), near its
    middle and on the brick grid, with half bricks at the jambs on every
    second course. doors (see parse_doors) gives any number of doorways,
    each at its own place; it replaces door / door_wall."""
    if bond != 'running':
        raise LayoutError('a custom shape is built in the running bond (it ties the corners '
                          'together); use wall_bond:=running')
    pts = custom_geometry(points, closed)
    segs = list(zip(pts, pts[1:] + (pts[:1] if closed else ())))
    n = len(segs)
    w, j = BRICK_WIDTH, JOINT_GAP
    m = BRICK_LENGTH + JOINT_GAP
    doors = parse_doors(doors) if doors else ([(door_wall, door, -1.0)] if door else [])
    gaps = {}
    for wall_no, count, at in doors:
        if not 1 <= wall_no <= n:
            raise LayoutError(f'a doorway is in wall {wall_no}, but this shape has walls 1 to '
                              f'{n}')
        a, b = segs[wall_no - 1]
        length = math.dist(a, b)
        a_through = -w / 2
        width = door_width(count)
        centre = length / 2 if at < 0 else at
        g0 = centre - width / 2
        g0 = a_through + round((g0 - a_through + j) / (m / 2)) * (m / 2) - j
        gaps.setdefault(wall_no - 1, []).append((g0, g0 + width))
    for i in gaps:
        gaps[i].sort()
        for (_, e0), (s1, _) in zip(gaps[i], gaps[i][1:]):
            if s1 - e0 < BRICK_LENGTH - 1e-6:
                raise LayoutError(f'two doorways in wall {i + 1} leave less than a whole '
                                  f'brick between them; move them apart')
    first, broken = corner_bond(segs, closed)
    slots = []
    for course in range(rows):
        runs = []
        for i, (a, b) in enumerate(segs):
            length = math.dist(a, b)
            start_free = not closed and i == 0
            end_free = not closed and i == n - 1
            # At corner k (where wall k starts) wall k runs through on the
            # courses where first[k] matches the course's parity, and wall
            # k - 1 runs through on the others.
            through_lo = not start_free and first[i] == course % 2
            through_hi = not end_free and first[(i + 1) % n] != course % 2
            # A wall running through a corner reaches the outside face (half a
            # width past the corner point); one butting against it stops a
            # joint short of the other wall's inside face. A free end reaches
            # half a width past its point too.
            lo = -w / 2 if start_free or through_lo else w / 2 + j
            hi = length + w / 2 if end_free or through_hi else length - w / 2 - j
            runs.append((through_lo, through_hi, i, a, b, lo, hi, start_free, end_free))
        # Lay order: first the brick at every corner a wall runs through
        # (the corner bricks), then the rest wall by wall, so the open fingers
        # never come down beside a brick that butts against a corner brick.
        course_pieces_ = []
        for through_lo, through_hi, i, a, b, lo, hi, start_free, end_free in runs:
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            lo_end = 'free' if start_free else 'corner'
            hi_end = 'free' if end_free else 'corner'
            if i in gaps:
                if (gaps[i][0][0] - lo < BRICK_LENGTH - 1e-6
                        or hi - gaps[i][-1][1] < BRICK_LENGTH - 1e-6):
                    raise LayoutError(f'a doorway in wall {i + 1} leaves less than a whole '
                                      f'brick between it and the corner or end; move it or '
                                      f'make the door narrower')
                pieces, left, left_end = [], lo, lo_end
                for g0, g1 in gaps[i]:
                    pieces += _module_pieces(left, g0, left_end, 'jamb', course)
                    left, left_end = g1, 'jamb'
                pieces += _module_pieces(left, hi, left_end, hi_end, course)
            else:
                pieces = _module_pieces(lo, hi, lo_end, hi_end, course)
            ux, uy = math.cos(yaw), math.sin(yaw)
            for k, (u, length) in enumerate(pieces):
                corner = ((k == 0 and through_lo) or (k == len(pieces) - 1 and through_hi))
                course_pieces_.append((0 if corner else 1, i, k, a[0] + u * ux, a[1] + u * uy,
                                       yaw, length))
        course_pieces_.sort(key=lambda p: p[:3])
        for col, (_, _, _, px, py, yaw, length) in enumerate(course_pieces_):
            slots.append(Slot(px, py, resting_height(course), yaw, course, col, length))
    return slots


def joint_offsets(slots):
    """For every vertical joint between two pieces lying end to end, how far
    it is from the nearest joint in the course below along the same wall
    line (m). Real brickwork keeps this at a quarter brick or more (the
    "lap"); a running bond gives half a brick. Free ends, door jambs and the
    joints where a butting wall meets a corner brick are not counted. Returns
    [(offset, slot)]."""
    def ends(s):
        ux, uy = math.cos(s.yaw), math.sin(s.yaw)
        h = s.length / 2 + JOINT_GAP / 2
        return [(s.x + ux * h, s.y + uy * h), (s.x - ux * h, s.y - uy * h)]
    by_course = {}
    for s in slots:
        by_course.setdefault(s.course, []).append(s)
    joints = {}
    for c, group in by_course.items():
        pts = []
        for s in group:
            for e in ends(s):
                # a joint: another piece of this course, in line, starts here
                for t in group:
                    if t is s or abs(math.sin(t.yaw - s.yaw)) > 1e-3:
                        continue
                    if any(math.dist(e, f) < 1e-3 for f in ends(t)):
                        pts.append((e, s))
                        break
        joints[c] = pts
    out = []
    for c, pts in joints.items():
        if c == 0:
            continue
        below = [e for e, _ in joints.get(c - 1, [])]
        for e, s in pts:
            near = [math.dist(e, f) for f in below]
            # only joints in the same wall line (the brick below this point
            # exists and is in line)
            out.append((min(near) if near else BRICK_LENGTH / 2, s))
    return out


def support_problem(slots):
    """First piece that would tip over when laid on the course below (its
    centre must lie between supported points on both sides), or None. Only
    the piece's own weight is checked; heavier loads are checked in Gazebo."""
    by_course = {}
    for s in slots:
        by_course.setdefault(s.course, []).append(s)
    for s in slots:
        if s.course == 0:
            continue
        below = by_course.get(s.course - 1, [])
        supported = []
        for i in range(21):
            f = -0.48 + 0.96 * i / 20
            px = s.x + f * s.length * math.cos(s.yaw)
            py = s.y + f * s.length * math.sin(s.yaw)
            if any(_distance_to_wall(px, py, b.x, b.y, b.yaw, b.length / 2,
                                     BRICK_WIDTH / 2) == 0.0 for b in below):
                supported.append(f * s.length)
        if not supported or min(supported) > -0.01 or max(supported) < 0.01:
            return s
    return None


def load_problem(slots, yaw):
    """For a straight wall (or arch) seen from the front: follow every
    piece's weight, plus everything resting on it, down to the ground, and
    return the first piece whose load falls outside what holds it up (it
    would tip), or None. A load spanning a joint is shared between the two
    pieces under it by the lever rule. No mortar, no friction limits."""
    ux, uy = math.cos(yaw), math.sin(yaw)
    pieces = []
    for s in slots:
        u = s.x * ux + s.y * uy
        pieces.append((s, u - s.length / 2, u + s.length / 2))
    rows = max(s.course for s in slots) + 1
    loads = {id(s): [(s.length, (lo + hi) / 2)] for s, lo, hi in pieces}
    for course in range(rows - 1, 0, -1):
        below = [(s, lo, hi) for s, lo, hi in pieces if s.course == course - 1]
        for s, lo, hi in [p for p in pieces if p[0].course == course]:
            w = sum(m for m, _ in loads[id(s)])
            at = sum(m * u for m, u in loads[id(s)]) / w
            spans = sorted((max(lo, blo), min(hi, bhi), b) for b, blo, bhi in below
                           if min(hi, bhi) - max(lo, blo) > 1e-6)
            if not spans or at < spans[0][0] + 0.005 or at > spans[-1][1] - 0.005:
                return s
            inside = [sp for sp in spans if sp[0] <= at <= sp[1]]
            if inside:
                loads[id(inside[0][2])].append((w, at))
                continue
            left = max((sp for sp in spans if sp[1] < at), key=lambda sp: sp[1])
            right = min((sp for sp in spans if sp[0] > at), key=lambda sp: sp[0])
            a, b = left[1], right[0]
            loads[id(left[2])].append((w * (b - at) / (b - a), a))
            loads[id(right[2])].append((w * (at - a) / (b - a), b))
    return None


def _reachable(x, y, z, yaw):
    try:
        kinematics.inverse(x, y, z, yaw=yaw)
        return True
    except kinematics.UnreachableError:
        return False


def reach_radius(travel_z):
    """How far from the base axis a brick on the ground can be picked
    (and lifted to travel_z), to 1 cm; for drawing the reach on the ground."""
    r = SUPPLY_MIN_RADIUS
    while r < 3.0 and _reachable(r + 0.01, 0.0, resting_height(0), 0.0) \
            and _reachable(r + 0.01, 0.0, travel_z, 0.0):
        r += 0.01
    return round(r, 2)


def _distance_to_wall(px, py, cx, cy, yaw, half_len, half_wid):
    """Distance from a point to a brick-shaped rectangle (0 if inside)."""
    dx, dy = px - cx, py - cy
    u = dx * math.cos(yaw) + dy * math.sin(yaw)
    v = -dx * math.sin(yaw) + dy * math.cos(yaw)
    ou = max(abs(u) - half_len, 0.0)
    ov = max(abs(v) - half_wid, 0.0)
    return math.hypot(ou, ov)


def rect_corners(x, y, yaw, length, width, grow=0.0):
    """Corners of a rectangle centred on (x, y), long side along yaw."""
    hl, hw = length / 2 + grow, width / 2 + grow
    out = []
    for u, v in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)):
        du, dv = _rot(u, v, yaw)
        out.append((x + du, y + dv))
    return out


def rects_overlap(a, b):
    """Separating-axis test for two convex polygons (corner lists, usually
    the four corners of a brick or a pallet)."""
    for poly in (a, b):
        n = len(poly)
        for i in range(n):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
            ax, ay = y1 - y2, x2 - x1
            pa = [ax * px + ay * py for px, py in a]
            pb = [ax * px + ay * py for px, py in b]
            if max(pa) <= min(pb) or max(pb) <= min(pa):
                return False
    return True


def finger_rects(slot):
    """The two open fingers (corner lists) as the gripper lowers a brick
    into `slot`."""
    nx, ny = -math.sin(slot.yaw), math.cos(slot.yaw)
    out = []
    for side in (1, -1):
        d = side * (FINGER_OPEN + FINGER_THICK / 2)
        out.append(rect_corners(slot.x + d * nx, slot.y + d * ny, slot.yaw,
                                FINGER_LENGTH, FINGER_THICK, FINGER_MARGIN))
    return out


def finger_clash(slots):
    """(slot, earlier slot) where the open fingers would come down on a
    piece already laid in the same course, or None."""
    for i, s in enumerate(slots):
        fingers = finger_rects(s)
        for t in slots[:i]:
            if t.course != s.course:
                continue
            body = rect_corners(t.x, t.y, t.yaw, t.length, BRICK_WIDTH)
            if any(rects_overlap(f, body) for f in fingers):
                return s, t
    return None


def _distance_to_slots(px, py, slots):
    """Distance from a point to the nearest piece of the structure."""
    return min(_distance_to_wall(px, py, s.x, s.y, s.yaw, s.length / 2, BRICK_WIDTH / 2)
               for s in slots)


def piece_kind(length):
    """'full' for a whole brick, 'half' for a half brick, 'cut' for any other
    cut piece."""
    if abs(length - BRICK_LENGTH) < 1e-6:
        return 'full'
    if abs(length - HALF_LENGTH) < 1e-6:
        return 'half'
    return 'cut'


def _grid_cells(count, columns, cx, y0, side, pitch):
    """A rows x columns grid, rows along world x centred on cx; the first row
    at |y| = y0 and further rows going away from the structure."""
    rows = -(-count // columns)
    return tuple((round(cx + (c - (columns - 1) / 2) * pitch, 4),
                  round(side * (y0 + r * pitch), 4) + 0.0)     # no -0.0
                 for r in range(rows) for c in range(columns))


def _zone_options(count, pitch, side, ok):
    """Every grid that holds `count` bricks with all used cells ok(), best
    first (closest to the base, then fewest rows), as
    (score, rows, |cx - 0.25|, columns, cells)."""
    out = []
    steps = [i * 0.125 for i in range(-12, 13)]
    y0s = [i * 0.125 for i in range(-4, 13)]
    for columns in range(min(count, SUPPLY_MAX_COLUMNS), 0, -1):
        rows = -(-count // columns)
        if rows > SUPPLY_MAX_ROWS:
            break
        offsets = [(c - (columns - 1) / 2) * pitch for c in range(columns)]
        for cx in steps:
            for y0 in y0s:
                far, wall_side = 0.0, False
                for k in range(count):
                    r, c = divmod(k, columns)
                    x = round(cx + offsets[c], 4)
                    y = round(side * (y0 + r * pitch), 4) + 0.0
                    if not ok(x, y):
                        break
                    far = max(far, math.hypot(x, y))
                    wall_side = wall_side or y * side < 0
                else:
                    # Prefer close to the base, and on the side away from the
                    # structure (out of the arm's way while it builds).
                    score = far + 0.3 * wall_side + 0.3 * (rows > columns)
                    out.append((round(score, 3), rows, abs(cx - 0.25), columns,
                                (count, columns, cx, y0, side, pitch)))
    out.sort(key=lambda o: o[:3])
    return [o[:4] + (_grid_cells(*o[4]),) for o in out[:40]]


def choose_supply(lengths, slots, side_y, travel_z, pitch=SUPPLY_PITCH):
    """Supply spots for supply bricks of these lengths, in two separate areas.

    Whole bricks go to the FULL area, half bricks and cut pieces to the HALF
    area; each is a neat rows x columns grid `pitch` apart, and the two areas
    are at least ZONE_GAP further apart than that. Both are on the side of
    the base away from the structure where possible, clear of the base and
    the structure, and every spot is checked with the inverse kinematics.
    Returns (spots, zones): spots[n - 1] is where brick n waits."""
    brick_half_diag = math.hypot(BRICK_LENGTH, BRICK_WIDTH) / 2
    z_pick = resting_height(0)
    side = -1.0 if side_y >= 0 else 1.0
    cache = {}

    def ok(x, y):
        if (x, y) not in cache:
            cache[(x, y)] = (
                math.hypot(x, y) >= SUPPLY_MIN_RADIUS
                and _distance_to_slots(x, y, slots) >= SUPPLY_WALL_MARGIN + brick_half_diag
                and _reachable(x, y, z_pick, 0.0) and _reachable(x, y, travel_z, 0.0))
        return cache[(x, y)]

    full = [n for n, length in enumerate(lengths, 1) if piece_kind(length) == 'full']
    part = [n for n, length in enumerate(lengths, 1) if piece_kind(length) != 'full']
    gap = pitch + ZONE_GAP

    def far_from(zones):
        taken = [c for z in zones for c in z.used]
        return lambda x, y: ok(x, y) and all(math.hypot(x - u, y - v) >= gap - 1e-9
                                             for u, v in taken)

    def place(name, bricks, zones):
        """One grid for these bricks, or two side by side if one doesn't fit."""
        if not bricks:
            return []
        opts = _zone_options(len(bricks), pitch, side, far_from(zones))
        if opts:
            _, rows, _, columns, cells = opts[0]
            return [SupplyZone(name, columns, rows, cells, tuple(bricks))]
        k = -(-len(bricks) // 2)
        for _, rows, _, columns, cells in _zone_options(k, pitch, side, far_from(zones))[:10]:
            first = SupplyZone(name, columns, rows, cells, tuple(bricks[:k]))
            more = _zone_options(len(bricks) - k, pitch, side, far_from(zones + [first]))
            if more:
                _, rows, _, columns, cells = more[0]
                return [first, SupplyZone(name, columns, rows, cells, tuple(bricks[k:]))]
        return None

    for order in (('full', full, 'half', part), ('half', part, 'full', full)):
        zones = place(order[0], order[1], [])
        if zones is not None:
            more = place(order[2], order[3], zones)
            if more is not None:
                zones = sorted(zones + more, key=lambda z: z.name != 'full')
                break
    else:
        raise ReachError(
            f'there is no room for {len(full)} full and {len(part)} half/cut supply bricks '
            f'in reachable rows and columns clear of the structure; make it smaller, use '
            f'fewer spares or a smaller supply_spacing')
    spots = [None] * len(lengths)
    for z in zones:
        for n, cell in zip(z.bricks, z.cells):
            spots[n - 1] = cell
    return tuple(spots), tuple(zones)


PICK_HOVER = 0.06            # must match grasp.HOVER: the arm stops this far above a brick
PALLET_SPAWN_GAP = 0.0005    # bricks are put into Gazebo this far above the layer below


def pallet_cells(cell_length):
    """(along, across) of every brick spot in one pallet layer, line by line,
    for pieces up to cell_length long (each piece sits centred in its cell)."""
    per_line = max(1, int((PALLET_LINE_LENGTH + PALLET_END_GAP + 1e-9)
                          // (cell_length + PALLET_END_GAP)))
    step = cell_length + PALLET_END_GAP
    return [(round((i - (per_line - 1) / 2) * step, 4),
             round((j - (PALLET_LINES - 1) / 2) * PALLET_PITCH, 4))
            for j in range(PALLET_LINES) for i in range(per_line)]


def pallet_layer_z(layer):
    """Centre height of a brick in pallet layer `layer` (0 = on the boards)."""
    return PALLET_HEIGHT + layer * (BRICK_HEIGHT + PALLET_SPAWN_GAP) \
        + BRICK_HEIGHT / 2 + PALLET_SPAWN_GAP


def _stack(bricks, lengths, full=False):
    """Split the bricks for one kind of piece into pallet loads and give each
    brick its (along, across, layer): numbers ascending = top first.
    full: a pallet comes full (PALLET_MAX_LAYERS layers); the bricks this
    build uses are the top of it, the rest is stock [(along, across, layer)].
    Returns [(load, placed, layers, stock)]."""
    cell = max(lengths[n - 1] for n in bricks)
    cells = pallet_cells(cell)
    per_pallet = len(cells) * PALLET_MAX_LAYERS
    loads = [bricks[i:i + per_pallet] for i in range(0, len(bricks), per_pallet)]
    out = []
    for load in loads:
        placed, stock = {}, []
        if full:
            top = PALLET_MAX_LAYERS - 1
            for k in range(per_pallet):                 # top layer first
                layer, c = top - k // len(cells), k % len(cells)
                spot = (cells[c][0], cells[c][1], layer)
                if k < len(load):
                    placed[load[k]] = spot
                else:
                    stock.append(spot)
            out.append((load, placed, PALLET_MAX_LAYERS, stock))
            continue
        for k, n in enumerate(reversed(load)):          # highest number at the bottom
            layer, c = divmod(k, len(cells))
            placed[n] = (cells[c][0], cells[c][1], layer)
        out.append((load, placed, -(-len(load) // len(cells)), stock))
    return out


def pallet_loads(lengths):
    """[(name, bricks, {brick: (along, across, layer)}, layers, stock)] for
    these supply pieces: whole bricks first (on full pallets), then half and
    cut pieces (only as many as the build needs)."""
    full = [n for n, length in enumerate(lengths, 1) if piece_kind(length) == 'full']
    part = [n for n, length in enumerate(lengths, 1) if piece_kind(length) != 'full']
    out = []
    for name, bricks in (('full', full), ('half', part)):
        if bricks:
            out += [(name, load, placed, layers, stock)
                    for load, placed, layers, stock in _stack(bricks, lengths, name == 'full')]
    return out


def pallet_top_z(lengths):
    """Highest brick centre when stacked on pallets (stock included)."""
    return max(pallet_layer_z(load[3] - 1) for load in pallet_loads(lengths))


# ------------------------------------------------- version 13: the robot's tray

def tray_capacity():
    return TRAY_LINE * TRAY_LAYERS


def tray_cells():
    """(dx, dy, z) of every spot on the tray, seen from the base axis with
    the robot at heading 0 (z = brick centre), bottom layer first: spot k
    is in layer k // TRAY_LINE. A shorter piece sits centred in its spot."""
    step = BRICK_LENGTH + TRAY_END_GAP
    out = []
    for layer in range(TRAY_LAYERS):
        z = TRAY_TOP + layer * (BRICK_HEIGHT + PALLET_SPAWN_GAP) + BRICK_HEIGHT / 2 \
            + PALLET_SPAWN_GAP
        for i in range(TRAY_LINE):
            out.append((TRAY_X, round((i - (TRAY_LINE - 1) / 2) * step, 4), round(z, 4)))
    return out


def tray_top_z():
    """Height of the top of a full tray stack."""
    return TRAY_TOP + TRAY_LAYERS * (BRICK_HEIGHT + PALLET_SPAWN_GAP) + PALLET_SPAWN_GAP


def tray_board():
    """(centre dx, size along x, size along y) of the tray board, from the
    base axis at heading 0."""
    across = TRAY_LINE * BRICK_LENGTH + (TRAY_LINE - 1) * TRAY_END_GAP + 2 * TRAY_EDGE
    return TRAY_X, BRICK_WIDTH + 2 * TRAY_EDGE, across


def tray_radius():
    """How far the tray reaches from the base axis (its outer corners)."""
    cx, sx, sy = tray_board()
    return math.hypot(abs(cx) + sx / 2, sy / 2)


def tray_spots(load, free=None):
    """{brick: tray spot index} for loading `load` (bricks in the order they
    will be needed) onto the free spots `free` (default all): the brick
    needed first goes highest, so the stack is picked from the top down."""
    free = sorted(range(tray_capacity()) if free is None else free)
    if len(load) > len(free):
        raise LayoutError(f'{len(load)} bricks do not fit on the tray ({len(free)} spots free)')
    return {n: free[k] for k, n in enumerate(reversed(load))}


def depot_pallets(bricks, lengths):
    """Delivery pallets outside the barrier (DEPOT_*) for these bricks
    (numbers, in the order they will be loaded): Pallet objects whose
    `bricks` are top layer first. lengths: piece length per brick number
    (1-based list)."""
    cells = pallet_cells(BRICK_LENGTH)
    per = len(cells) * PALLET_MAX_LAYERS
    if len(bricks) > per * DEPOT_PALLETS:
        raise LayoutError(f'{len(bricks)} bricks need more than {DEPOT_PALLETS} delivery '
                          f'pallets; make the structure smaller')
    out = []
    for k in range(0, len(bricks), per):
        load = list(bricks[k:k + per])
        x, y = DEPOT_X0 + (k // per) * DEPOT_DX, DEPOT_Y
        layers = -(-len(load) // len(cells))
        spots = []
        for j, n in enumerate(load):            # the first to be loaded on top
            layer = layers - 1 - j // len(cells)
            u, v = cells[j % len(cells)]
            spots.append((round(x + u, 4), round(y + v, 4), round(pallet_layer_z(layer), 4)))
        out.append(Pallet('full', x, y, 0.0, layers, tuple(load), tuple(spots)))
    return out


def swing_cost(x, y, slots):
    """Mean base turn (rad) from a supply spot at (x, y) to the slots. The
    base turns at most half a turn either way and can't wrap round, so
    this is the plain difference of the angles."""
    if not slots:
        return 0.0
    a = math.atan2(y, x)
    return sum(abs(a - math.atan2(s.y, s.x)) for s in slots) / len(slots)


def _slot_rects(slots):
    return [rect_corners(s.x, s.y, s.yaw, s.length, BRICK_WIDTH) for s in slots]


def choose_pallets(lengths, slots, side_y, travel_z, avoid=()):
    """Put the supply on pallets. Each pallet is tried round the base (the
    side away from the structure first, then closest to the base), heading
    along or across the line to the base; a spot is taken when every brick on
    it can be picked (grip, hover and travel height checked with the inverse
    kinematics), the pallet keeps PALLET_MIN_RADIUS from the base axis and
    PALLET_GAP from the structure and the other pallets.
    avoid: more ground to keep clear (rects), e.g. where a mobile base drives.
    Returns (spots, heights, headings, pallets)."""
    loads = pallet_loads(lengths)
    if sum(1 for name, *_ in loads if name == 'full') > MAX_PALLETS:
        raise ReachError(f'{len(lengths)} supply bricks need more than {MAX_PALLETS} pallets; '
                         f'make the structure smaller')
    wall = _slot_rects(slots) + list(avoid)
    pallets = []
    candidates = []
    for i in range(48):
        t = 2 * math.pi * i / 48
        for k in range(17):
            r = 0.60 + 0.05 * k
            x, y = round(r * math.cos(t), 4), round(r * math.sin(t), 4)
            # Nearest the structure in base angle first: every brick is a swing
            # there and back, the biggest part of each brick's time.
            score = round(swing_cost(x, y, slots) + 0.3 * r, 3)
            for yaw in (t + math.pi / 2, t):
                candidates.append((score, x, y, math.atan2(math.sin(yaw), math.cos(yaw))))
    candidates.sort(key=lambda c: c[0])

    def fits(x, y, yaw, placed, layers):
        if _distance_to_wall(0.0, 0.0, x, y, yaw, PALLET_LENGTH / 2,
                             PALLET_WIDTH / 2) < PALLET_MIN_RADIUS:
            return None
        body = rect_corners(x, y, yaw, PALLET_LENGTH, PALLET_WIDTH, PALLET_GAP)
        if any(rects_overlap(body, w) for w in wall):
            return None
        if any(rects_overlap(body, p.corners()) for p in pallets):
            return None
        spots = {}
        for n, (u, v, layer) in placed.items():
            du, dv = _rot(u, v, yaw)
            sx, sy, sz = round(x + du, 4), round(y + dv, 4), pallet_layer_z(layer)
            for z in (sz, sz + PICK_HOVER, travel_z):
                if not _reachable(sx, sy, z, yaw):
                    return None
            spots[n] = (sx, sy, sz)
        return spots

    for name, load, placed, layers, stock in loads:
        for _, x, y, yaw in candidates:
            spots = fits(x, y, yaw, placed, layers)
            if spots is not None:
                left = []
                for u, v, layer in stock:
                    du, dv = _rot(u, v, yaw)
                    left.append((round(x + du, 4), round(y + dv, 4), pallet_layer_z(layer)))
                pallets.append(Pallet(name, x, y, yaw, layers, tuple(load),
                                      tuple(spots[n] for n in load), tuple(left)))
                break
        else:
            raise ReachError(
                f'there is no room for a pallet of {len(load)} '
                f'{"whole bricks" if name == "full" else "half bricks and cut pieces"} '
                f'within reach and clear of the structure; move the structure, make it '
                f'smaller or use supply_style:=grid')
    xy, zs, yaws = [None] * len(lengths), [0.0] * len(lengths), [0.0] * len(lengths)
    for p in pallets:
        for n, (sx, sy, sz) in zip(p.bricks, p.spots):
            xy[n - 1], zs[n - 1], yaws[n - 1] = (sx, sy), sz, p.yaw
    return tuple(xy), tuple(zs), tuple(yaws), tuple(pallets)


def _pile_body(x, y, yaw, length, grow=0.0):
    return rect_corners(x, y, yaw, length, BRICK_WIDTH, grow)


def _pile_fingers(x, y, yaw, room=HEAP_FINGER_ROOM):
    """The two open fingers round a brick at (x, y, yaw), grown by
    FINGER_MARGIN + room."""
    nx, ny = -math.sin(yaw), math.cos(yaw)
    return [rect_corners(x + d * nx, y + d * ny, yaw, FINGER_LENGTH, FINGER_THICK,
                         FINGER_MARGIN + room)
            for d in (FINGER_OPEN + FINGER_THICK / 2, -(FINGER_OPEN + FINGER_THICK / 2))]


def _hull(points):
    """Convex hull (counter-clockwise) of 2-D points."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _inside(px, py, poly):
    """True if (px, py) is inside the convex counter-clockwise polygon."""
    if len(poly) < 3:
        return False
    for i in range(len(poly)):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % len(poly)]
        if (bx - ax) * (py - ay) - (by - ay) * (px - ax) < 0:
            return False
    return True


def heap_layer_z(layer):
    """Centre height of a brick in heap layer `layer` (0 = on the ground)."""
    return layer * (BRICK_HEIGHT + HEAP_SPAWN_GAP) + BRICK_HEIGHT / 2 + HEAP_SPAWN_GAP


def _ccw(poly):
    area = sum(poly[i][0] * poly[(i + 1) % len(poly)][1]
               - poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly)))
    return poly if area > 0 else poly[::-1]


def _clip(subject, clip):
    """Intersection of two convex polygons (Sutherland-Hodgman)."""
    out = _ccw(list(subject))
    clip = _ccw(list(clip))
    for i in range(len(clip)):
        (ax, ay), (bx, by) = clip[i], clip[(i + 1) % len(clip)]
        inp, out = out, []
        if not inp:
            break

        def side(p):
            return (bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax)
        for k in range(len(inp)):
            p, q = inp[k], inp[(k + 1) % len(inp)]
            sp, sq = side(p), side(q)
            if sp >= 0:
                out.append(p)
            if (sp >= 0) != (sq >= 0):
                t = sp / (sp - sq)
                out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out


def _inside_by(px, py, poly):
    """How far (px, py) lies inside the convex polygon (negative = outside)."""
    poly = _ccw(poly)
    best = None
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        side = max(math.hypot(bx - ax, by - ay), 1e-12)
        d = ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / side
        best = d if best is None else min(best, d)
    return -1.0 if best is None else best


def heap_neat(rows, per_row, cell=None):
    """The neat heap before any brick is put off line: [(u, v, yaw, layer)],
    bottom layer first. Layer 0 is `rows` rows of `per_row` bricks end to end
    along u; each layer above is turned 90 deg and stays HEAP_INSET inside
    the one below, so the heap narrows to its top."""
    cell = cell or BRICK_LENGTH
    out = []
    along_u, n_rows, n_per = True, rows, per_row
    for layer in range(HEAP_MAX_LAYERS):
        if n_rows < 1 or n_per < 1:
            break
        for j in range(n_rows):
            across = (j - (n_rows - 1) / 2) * HEAP_PITCH
            for i in range(n_per):
                along = (i - (n_per - 1) / 2) * (cell + HEAP_END_GAP)
                out.append((along, across, 0.0, layer) if along_u
                           else (across, along, math.pi / 2, layer))
        ext_along = n_per * cell + (n_per - 1) * HEAP_END_GAP
        ext_across = (n_rows - 1) * HEAP_PITCH + BRICK_WIDTH
        room = ext_along - BRICK_WIDTH - 2 * HEAP_INSET
        n_rows = int(room / HEAP_PITCH + 1e-9) + 1 if room >= 0 else 0
        n_per = int((ext_across - 2 * HEAP_INSET + HEAP_END_GAP) / (cell + HEAP_END_GAP)
                    + 1e-9)
        along_u = not along_u
    return out


def _heap_fits(cand, placed, length):
    """Can a brick go at cand = (u, v, yaw, layer) given the bricks already
    placed ({layer: [(u, v, yaw)]})? Same layer: no touching, fingers clear
    both ways. Layer above 0: it rests flat with its centre HEAP_SUPPORT
    inside the bricks under it."""
    u, v, yaw, layer = cand
    body = _pile_body(u, v, yaw, length)
    grown = _pile_body(u, v, yaw, length, 0.003)
    fingers = _pile_fingers(u, v, yaw)
    reach = math.hypot(length, BRICK_WIDTH) + 0.2
    for ou, ov, oyaw in placed.get(layer, ()):
        if abs(ou - u) > reach or abs(ov - v) > reach:
            continue
        other = _pile_body(ou, ov, oyaw, length)
        if rects_overlap(grown, other) or any(rects_overlap(f, other) for f in fingers) \
                or any(rects_overlap(f, body) for f in _pile_fingers(ou, ov, oyaw)):
            return False
    if layer == 0:
        return True
    touch = []
    for ou, ov, oyaw in placed.get(layer - 1, ()):
        if abs(ou - u) > reach or abs(ov - v) > reach:
            continue
        part = _clip(body, _pile_body(ou, ov, oyaw, length))
        if len(part) >= 3:
            touch += part
    hull = _hull([(round(a, 6), round(b, 6)) for a, b in touch])
    return len(hull) >= 3 and _inside_by(u, v, hull) >= HEAP_SUPPORT


@functools.lru_cache(maxsize=256)
def heap_bricks(rows, per_row, seed=HEAP_SEED, cell=None):
    """The heap as it is stacked: [(u, v, yaw, layer)], bottom layer first.
    Each brick is put a little off its neat spot (a whole layer may sit off
    centre too); a brick that can't be put down safely there is tried nearer
    its neat spot, and left out if even that fails."""
    cell = cell or BRICK_LENGTH
    rng = random.Random(seed * 1000 + rows * 10 + per_row)
    neat = heap_neat(rows, per_row, cell)
    placed, out = {}, []
    for layer in sorted({b[3] for b in neat}):
        shift = ((rng.uniform(-1, 1) * HEAP_LAYER_SHIFT, rng.uniform(-1, 1) * HEAP_LAYER_SHIFT)
                 if layer else (0.0, 0.0))
        for u, v, yaw, _ in (b for b in neat if b[3] == layer):
            for k in (1.0, 0.6, 0.3, 0.0):
                cand = (round(u + shift[0] + k * rng.uniform(-1, 1) * HEAP_JITTER, 4),
                        round(v + shift[1] + k * rng.uniform(-1, 1) * HEAP_JITTER, 4),
                        round(yaw + k * rng.uniform(-1, 1) * HEAP_TURN, 4), layer)
                if _heap_fits(cand, placed, cell):
                    placed.setdefault(layer, []).append(cand[:3])
                    out.append(cand)
                    break
    return tuple(out)


@functools.lru_cache(maxsize=256)
def heap_size(need):
    """(rows, per_row, bricks) of the heap for `need` whole bricks or more:
    a compact hill (3 layers or more, 2 or more bricks a row), the fewest
    bricks with a bonus for a taller, rounder hill. None if none holds them."""
    best = None
    for rows in range(2, 10):
        for per_row in range(2, 6):
            got = heap_bricks(rows, per_row)
            layers = 1 + max(b[3] for b in got)
            if len(got) < need or layers < 3:
                continue
            us = [b[0] for b in got if b[3] == 0]
            vs = [b[1] for b in got if b[3] == 0]
            du = max(us) - min(us) + BRICK_LENGTH
            dv = max(vs) - min(vs) + BRICK_WIDTH
            key = (len(got) + 2 * (5 - min(layers, 5)) + 4 * (max(du, dv) / min(du, dv) - 1),
                   du * dv)
            if best is None or key < best[0]:
                best = (key, rows, per_row, got)
    return None if best is None else best[1:]


def heap_need(full_bricks):
    """Whole bricks the heap holds: the build's plus stock."""
    return full_bricks + max(HEAP_MIN_EXTRA, math.ceil(full_bricks * HEAP_EXTRA))


def _offcut_cells(count, cell):
    """A flat group of half bricks / cut pieces: [(u, v)], up to 3 a row."""
    per = min(3, count)
    rows = -(-count // per)
    return [((i - (per - 1) / 2) * (cell + HEAP_END_GAP), (j - (rows - 1) / 2) * HEAP_PITCH)
            for j in range(rows) for i in range(per)][:count]


def choose_pile(lengths, slots, side_y, travel_z, shape=None, avoid=()):
    """Put the supply in a heap (see HEAP_*). Returns (xy per supply brick,
    heading per brick, height per brick, heap centre, (heap centre[, offcut
    group centre]), stock bricks [(x, y, z, yaw, length)], heap layers).
    shape = heap_size() result, if worked out already; avoid: more ground to
    keep clear (rects)."""
    full = [n for n, length in enumerate(lengths, 1) if piece_kind(length) == 'full']
    part = [n for n, length in enumerate(lengths, 1) if piece_kind(length) != 'full']
    shape = shape or heap_size(heap_need(len(full)))
    if shape is None:
        raise PileRoomError(f'{len(full)} bricks are too many for one heap; use '
                            f'supply_style:=pallet')
    _, _, local = shape
    # Bricks in use: the top of the heap (top layer first); the rest is stock.
    order = sorted(range(len(local)), key=lambda k: (-local[k][3], k))
    used, stock = order[:len(full)], order[len(full):]
    cell = max((lengths[n - 1] for n in part), default=HALF_LENGTH)
    offcuts = _offcut_cells(len(part), cell) if part else []
    outline = _hull([c for r in _slot_rects(slots) for c in r]) if slots else []
    wall = [(s.x, s.y, s.length / 2 + BRICK_WIDTH + HEAP_CLEAR + 0.12,
             rect_corners(s.x, s.y, s.yaw, s.length, BRICK_WIDTH, HEAP_CLEAR)) for s in slots]
    for r in avoid:
        cx, cy = sum(p[0] for p in r) / len(r), sum(p[1] for p in r) / len(r)
        wall.append((cx, cy, max(math.dist((cx, cy), p) for p in r) + BRICK_LENGTH, r))
    z0 = heap_layer_z(0)
    bands = [reach_band(z) for z in (z0, z0 + PICK_HOVER, travel_z)]
    far = min(b[1] for b in bands) - HEAP_REACH_MARGIN

    def place(cx, cy, th, cells):
        c, s_ = math.cos(th), math.sin(th)
        return [(round(cx + u * c - v * s_, 4), round(cy + u * s_ + v * c, 4),
                 math.atan2(math.sin(th + yaw), math.cos(th + yaw)), layer)
                for u, v, yaw, layer in cells]

    def clear(bricks, length, others=()):
        for x, y, yaw, _ in bricks:
            body = _pile_body(x, y, yaw, length)
            if any(math.hypot(px, py) < HEAP_MIN_RADIUS for px, py in body):
                return False
            for sx, sy, bound, rect in wall:
                if math.hypot(x - sx, y - sy) < bound and rects_overlap(body, rect):
                    return False
            grown = _pile_body(x, y, yaw, length, HEAP_CLEAR / 2)
            for ox, oy, oyaw, olen in others:
                if math.hypot(x - ox, y - oy) < 0.6 and rects_overlap(
                        grown, _pile_body(ox, oy, oyaw, olen, HEAP_CLEAR / 2)):
                    return False
        return True

    def pickable(bricks):
        for x, y, yaw, layer in bricks:
            if math.hypot(x, y) > far:
                return False
            z = heap_layer_z(layer)
            for zz in (z, z + PICK_HOVER, travel_z):
                if not _reachable(x, y, zz, yaw):
                    return False
        return True

    candidates = []
    for i in range(48):
        t = 2 * math.pi * i / 48
        for r in (0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4):
            cx, cy = round(r * math.cos(t), 3), round(r * math.sin(t), 3)
            if _inside(cx, cy, outline):
                continue                     # inside a box or ring: no room to work
            score = round(swing_cost(cx, cy, slots) + 0.3 * r, 3)
            for th in (t, t + math.pi / 2):
                candidates.append((score, cx, cy, th))
    candidates.sort(key=lambda c: c[0])
    for _, cx, cy, th in candidates:
        bricks = place(cx, cy, th, local)
        if not pickable([bricks[k] for k in used]) or not clear(bricks, BRICK_LENGTH):
            continue
        group, gcentre = [], None
        if part:
            heap_list = [(x, y, yaw, BRICK_LENGTH) for x, y, yaw, _ in bricks]
            for _, gx, gy, gth in sorted(candidates,
                                         key=lambda c: math.dist((c[1], c[2]), (cx, cy))):
                if math.dist((gx, gy), (cx, cy)) > 1.2:
                    break
                cells = place(gx, gy, gth, [(u, v, 0.0, 0) for u, v in offcuts])
                if pickable(cells) and clear(cells, cell, heap_list):
                    group, gcentre = cells, (gx, gy)
                    break
            if not group:
                continue
        xy, zs, yaws = [None] * len(lengths), [0.0] * len(lengths), [0.0] * len(lengths)
        for n, k in zip(full, used):
            x, y, yaw, layer = bricks[k]
            xy[n - 1], zs[n - 1], yaws[n - 1] = (x, y), heap_layer_z(layer), yaw
        for n, (x, y, yaw, layer) in zip(part, group):
            xy[n - 1], zs[n - 1], yaws[n - 1] = (x, y), heap_layer_z(0), yaw
        left = tuple((bricks[k][0], bricks[k][1], round(heap_layer_z(bricks[k][3]), 4),
                      bricks[k][2], BRICK_LENGTH) for k in stock)
        heaps = ((cx, cy),) + ((gcentre,) if gcentre else ())
        return (tuple(xy), tuple(yaws), tuple(zs), (cx, cy), heaps, left,
                1 + max(b[3] for b in local))
    raise PileRoomError(f'there is no room for a heap of {len(local)} bricks within reach '
                        f'and clear of the structure; move the structure, make it smaller '
                        f'or use supply_style:=pallet')


def choose_drop_spot(slots, pallets, side_y, travel_z, pile=()):
    """Clear ground within reach for the 'drop' fault test (a brick put down
    as if it had fallen off), away from the structure, the pallets and any
    pile bricks (pile: (x, y, yaw, length) each)."""
    side = -1.0 if side_y >= 0 else 1.0
    margin = SUPPLY_WALL_MARGIN + math.hypot(BRICK_LENGTH, BRICK_WIDTH) / 2
    best = None
    for i in range(72):
        t = 2 * math.pi * i / 72
        for k in range(15):
            r = SUPPLY_MIN_RADIUS + 0.05 * k
            x, y = round(r * math.cos(t), 4), round(r * math.sin(t), 4)
            if _distance_to_slots(x, y, slots) < margin:
                continue
            if any(_distance_to_wall(x, y, p.x, p.y, p.yaw, PALLET_LENGTH / 2,
                                     PALLET_WIDTH / 2) < margin for p in pallets):
                continue
            if any(_distance_to_wall(x, y, px, py, pyaw, plen / 2, BRICK_WIDTH / 2)
                   < margin for px, py, pyaw, plen in pile):
                continue
            if not (_reachable(x, y, resting_height(0), 0.0) and _reachable(x, y, travel_z, 0.0)):
                continue
            score = r + 0.4 * (y * side < 0)
            if best is None or score < best[0]:
                best = (score, x, y)
    return () if best is None else (best[1], best[2])


def _whole_number(name, value, low, high):
    try:
        ok = int(value) == value and low <= value <= high
    except (TypeError, ValueError):
        ok = False
    if not ok:
        raise LayoutError(f'{name} must be a whole number from {low} to {high}')
    return int(value)


def shape_name(shape):
    shape = str(shape).strip().lower()
    return SHAPE_ALIASES.get(shape, shape)


def robot_side_name(side):
    """'inside' or 'outside' (None / '' = the default). LayoutError if neither."""
    side = DEFAULT_ROBOT_SIDE if side in (None, '') else str(side).strip().lower()
    if side not in ROBOT_SIDES:
        raise LayoutError(f'circle_robot must be one of {", ".join(ROBOT_SIDES)}')
    return side


def default_centre(shape, robot_side=DEFAULT_ROBOT_SIDE):
    """(x, y) used for a shape when no centre is given."""
    shape = shape_name(shape)
    if shape == 'circle' and robot_side == 'outside':
        return CIRCLE_OUTSIDE_CENTRE
    return SHAPE_CENTRE.get(shape, (DEFAULT_X, DEFAULT_Y))


def default_columns(shape, robot_side=DEFAULT_ROBOT_SIDE):
    """Bricks per course when none are given."""
    shape = shape_name(shape)
    if shape == 'circle' and robot_side == 'outside':
        return CIRCLE_OUTSIDE_COLUMNS
    return SHAPE_COLUMNS[shape]


def circle_min_columns(robot_side=DEFAULT_ROBOT_SIDE):
    """Smallest ring for this robot side."""
    return CIRCLE_OUTSIDE_MIN_COLUMNS if robot_side == 'outside' else CIRCLE_MIN_COLUMNS


def centre_value(v):
    """A centre coordinate as typed: None for 'auto' / '' (the shape's
    default), else a float."""
    if v is None or str(v).strip().lower() in ('', 'auto', 'none', 'default'):
        return None
    return float(v)


def ring_problem(x, y, rho, robot_side=DEFAULT_ROBOT_SIDE):
    """Why a ring centred at (x, y) with centre-line radius rho does not
    have the robot on the asked side, or None if it does ('inside': the
    robot stands inside the ring; 'outside': entirely outside it)."""
    d = math.hypot(x, y)
    if robot_side == 'outside':
        outer = rho + BRICK_WIDTH / 2
        if d > outer:
            return None
        return (f'the robot should stand outside the circle, but its axis is {d:.2f} m '
                f'from the centre ({x:g}, {y:g}), within the ring (its outside edge is '
                f'{outer:.2f} m from the centre); move the centre further from the robot '
                f'or use circle_robot:=inside')
    inner = rho - BRICK_WIDTH / 2
    if d < inner:
        return None
    return (f'a circle is a work area built round the robot, but the robot axis is '
            f'{d:.2f} m from the centre ({x:g}, {y:g}), outside the ring (its inside edge is '
            f'{inner:.2f} m from the centre); centre the circle on the robot (0, 0), '
            f'or use circle_robot:=outside to build it beside the robot')


def _make_slots(shape, columns, rows, x, y, yaw, bond, depth, radius, opening, step,
                door=DEFAULT_DOOR):
    """Slots for a shape (no reach checks)."""
    if shape == 'straight':
        slots, depth, radius = wall_slots(columns, rows, x, y, yaw, bond), 0, 0.0
    elif shape == 'curve':
        slots, radius = curve_slots(columns, rows, x, y, yaw, radius, bond)
        depth = 0
    elif shape == 'circle':
        slots, radius = circle_slots(columns, rows, x, y, bond)
        depth, yaw = 0, 0.0
    elif shape == 'arch':
        slots = arch_slots(columns, rows, x, y, yaw, opening, step, bond)
        depth, radius = 0, 0.0
    elif shape == 'room':
        if bond != 'running':
            raise LayoutError('a room is built in the running bond (it ties the corners '
                              'and the door jambs together); use wall_bond:=running')
        depth = _whole_number('wall_depth', depth or SHAPE_DEPTH['room'], 2, MAX_COLUMNS)
        door = _whole_number('wall_door', door, 1, MAX_COLUMNS)
        if door > columns - 2 * ROOM_SIDE_MIN - 1:
            raise LayoutError(f'a doorway {door} bricks wide leaves too little wall beside it '
                              f'in a room {columns} bricks long; the most is '
                              f'{max(0, columns - 2 * ROOM_SIDE_MIN - 1)}')
        slots, radius = box_slots(columns, depth, rows, x, y, yaw, bond, door), 0.0
    else:
        if shape == 'box':
            depth = columns
        else:
            depth = _whole_number('wall_depth', depth or SHAPE_DEPTH['rectangle'],
                                  1 if bond == 'stack' else 2, MAX_COLUMNS)
        slots, radius = box_slots(columns, depth, rows, x, y, yaw, bond), 0.0
    if shape != 'arch':
        opening, step = 0, 0.0
    if shape != 'room':
        door = 0
    return slots, depth, radius, yaw, opening, step, door


def reach_band(z):
    """(nearest, farthest) distance from the base axis at which the gripper,
    pointing down, can put its grip point at height z; to 5 mm."""
    key = round(z, 3)
    if key not in _REACH_CACHE:
        good = []
        for i in range(10, 560):
            r = i * 0.005
            try:
                kinematics.inverse(r, 0.0, z)
                good.append(r)
            except kinematics.UnreachableError:
                pass
        _REACH_CACHE[key] = (min(good), max(good)) if good else (0.0, 0.0)
    return _REACH_CACHE[key]


_REACH_CACHE = {}


def _reach_message(s, z):
    r = math.hypot(s.x, s.y)
    near, far = reach_band(z)
    where = (f'course {s.course + 1}, piece {s.column + 1} at ({s.x:.2f}, {s.y:.2f}) is '
             f'{r:.2f} m from the robot base')
    if r > far:
        return (f'{where}, but the arm reaches only {far:.2f} m at that height; move the '
                f'structure closer or make it smaller')
    if r < near:
        return (f'{where}, but the gripper cannot come closer than {near:.2f} m at that '
                f'height; move the structure further from the base')
    return f'{where} and can\'t be reached at that height'


def plan(*args, brick=None, **kw):
    """Full layout for a structure. `columns` is bricks per course along
    the main run and `rows` the courses (0 or None = the shape's default).
    x / y None = the shape's default centre (a circle goes round the robot,
    or beside it with robot_side='outside'). brick: the brick type (None =
    the one in use, see set_brick)."""
    if brick not in (None, ''):
        set_brick(brick)
    return replace(_plan(*args, **kw), brick=BRICK.key)


def _plan(columns=None, rows=None, x=None, y=None,
          yaw_deg=DEFAULT_YAW_DEG, bond=DEFAULT_BOND, shape=DEFAULT_SHAPE,
          depth=0, radius=DEFAULT_RADIUS, spares=DEFAULT_SPARES,
          supply_spacing=None, opening=DEFAULT_OPENING, step=DEFAULT_STEP,
          supply_style=DEFAULT_SUPPLY_STYLE, robot_side=DEFAULT_ROBOT_SIDE, door=DEFAULT_DOOR,
          points=None, closed=True, door_wall=DEFAULT_DOOR_WALL, doors=None, plan_text=None):
    shape = shape_name(shape)
    if shape not in SHAPES:
        raise LayoutError(f'wall_shape must be one of {", ".join(SHAPES)}')
    robot_side = robot_side_name(robot_side)
    bond = str(bond).strip().lower()
    if bond not in BONDS:
        raise LayoutError(f'wall_bond must be one of {", ".join(BONDS)}')
    if columns is None or columns == 0:
        columns = default_columns(shape, robot_side)
    if rows is None or rows == 0:
        rows = SHAPE_ROWS.get(shape, DEFAULT_ROWS)
    columns = _whole_number('wall_columns', columns, 1, MAX_COLUMNS)
    rows = _whole_number('wall_rows', rows, 1, MAX_ROWS)
    supply_spacing = (max(SUPPLY_PITCH, MIN_SUPPLY_SPACING) if supply_spacing in (None, 0)
                      else float(supply_spacing))
    if not MIN_SUPPLY_SPACING - 1e-9 <= supply_spacing <= MAX_SUPPLY_SPACING + 1e-9:
        raise LayoutError(f'supply_spacing must be from {MIN_SUPPLY_SPACING:.2f} to '
                          f'{MAX_SUPPLY_SPACING:.2f} m (centre to centre); smaller and '
                          f'the bricks or the open fingers would touch')
    supply_style = str(supply_style).strip().lower()
    if supply_style not in SUPPLY_STYLES:
        raise LayoutError(f'supply_style must be one of {", ".join(SUPPLY_STYLES)}')
    if supply_style == 'tray' and shape != 'custom':
        raise LayoutError('supply_style tray (bricks on the robot) is for custom shapes; '
                          'use pallet, pile or grid')
    opening, step = int(opening), float(step)
    step = _step(step)
    spares = _whole_number('spare_bricks', spares, 0, MAX_SPARES)
    yaw = math.radians(yaw_deg)
    dx, dy = default_centre(shape, robot_side)
    x, y = centre_value(x), centre_value(y)
    x = dx if x is None else x
    y = dy if y is None else y
    radius = float(radius)
    if shape == 'custom':
        if plan_text:
            # A house drawn with characters: its front wall's middle at (x, y).
            read = text_plan(plan_decode(plan_text), (x, y))
            points, closed, doors = read['points'], read['closed'], read['doors']
            door = 0                  # the plan's D's are the only doorways
        return _plan_custom(points, bool_value(closed), rows, bond, door, door_wall, spares,
                            supply_spacing, supply_style, doors, plan_text or '')

    slots, depth, radius, yaw, opening, step, door = _make_slots(
        shape, columns, rows, x, y, yaw, bond, depth, radius, opening, step, door)
    if shape == 'circle':
        if robot_side == 'inside' and columns < CIRCLE_MIN_COLUMNS:
            raise LayoutError(f'a circle is built round the robot, so it needs at least '
                              f'{CIRCLE_MIN_COLUMNS} bricks per course (a smaller ring '
                              f'comes too close to the base for the gripper)')
        problem = ring_problem(x, y, radius, robot_side)
        if problem:
            raise ReachError(problem)

    top_place = resting_height(rows - 1) + PLACE_CLEARANCE
    lengths = tuple(s.length for s in slots) + (BRICK_LENGTH,) * spares
    heap = None
    if supply_style == 'pallet':
        supply_top = pallet_top_z(lengths)
    elif supply_style == 'pile':
        heap = heap_size(heap_need(sum(1 for n in lengths if piece_kind(n) == 'full')))
        if heap is None:
            raise PileRoomError(f'{len(lengths)} bricks are too many for one heap; use '
                                f'supply_style:=pallet')
        supply_top = heap_layer_z(max(b[3] for b in heap[2]))
    else:
        supply_top = resting_height(0)
    travel_z = max(supply_top, top_place) + LIFT

    # Keep the structure clear of the base.
    hw = BRICK_WIDTH / 2
    for s in slots:
        hl = s.length / 2
        for du, dv in ((hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw)):
            cx, cy = _rot(du, dv, s.yaw)
            if math.hypot(s.x + cx, s.y + cy) < WALL_MIN_RADIUS:
                raise ReachError(
                    f'course {s.course + 1}, piece {s.column + 1} comes within '
                    f'{math.hypot(s.x + cx, s.y + cy):.2f} m of the robot axis (the base '
                    f'needs {WALL_MIN_RADIUS:.2f} m); move the structure away from the robot')

    # Pieces of one course must not overlap each other.
    for i, a in enumerate(slots):
        ca = rect_corners(a.x, a.y, a.yaw, a.length, BRICK_WIDTH, -JOINT_GAP * 0.3)
        for b in slots[i + 1:]:
            if b.course == a.course and rects_overlap(
                    ca, rect_corners(b.x, b.y, b.yaw, b.length, BRICK_WIDTH, -JOINT_GAP * 0.3)):
                raise LayoutError(f'pieces {a.column + 1} and {b.column + 1} of course '
                                  f'{a.course + 1} would overlap')
    tipping = support_problem(slots)
    if tipping:
        raise LayoutError(f'course {tipping.course + 1}, piece {tipping.column + 1} would '
                          f'not rest safely on the course below')
    if shape in ('straight', 'arch'):
        # Every stage of the build must stand, not only the finished wall.
        for k in range(2, len(slots) + 1):
            tipping = load_problem(slots[:k], yaw)
            if tipping:
                hint = ('; an arch needs the running bond so the bricks above hold '
                        'the overhanging bricks down' if bond == 'stack' and shape == 'arch'
                        else '; try a smaller step, a narrower opening or a wider wall')
                raise LayoutError(f'course {tipping.course + 1}, piece {tipping.column + 1} '
                                  f'would tip over under the bricks above it{hint}')

    clash = finger_clash(slots)
    if clash:
        s, t = clash
        raise LayoutError(
            f'the gripper fingers would hit course {t.course + 1}, piece {t.column + 1} '
            f'while laying piece {s.column + 1}; change the size of the structure')

    for s in slots:
        for z in (s.z + PLACE_CLEARANCE, travel_z):
            if not _reachable(s.x, s.y, z, s.yaw):
                raise ReachError(_reach_message(s, z))

    if supply_style == 'grid':
        supply, zones = choose_supply(lengths, slots, y, travel_z, supply_spacing)
        return replace(Layout(columns, rows, x, y, yaw, bond, tuple(slots), supply, travel_z,
                              shape, depth, radius, lengths, supply_spacing, opening, step,
                              zones, supply_style), robot_side=robot_side, door=door)
    if supply_style == 'pile':
        supply, headings, heights, centre, heaps, stock, layers = choose_pile(
            lengths, slots, y, travel_z, heap)
        pile = ([(px, py, h, n) for (px, py), h, n in zip(supply, headings, lengths)]
                + [(sx, sy, syaw, sl) for sx, sy, _, syaw, sl in stock])
        drop = choose_drop_spot(slots, (), y, travel_z, pile)
        return Layout(columns, rows, x, y, yaw, bond, tuple(slots), supply, travel_z,
                      shape, depth, radius, lengths, supply_spacing, opening, step, (),
                      supply_style, (), heights, headings, drop, centre, heaps, robot_side,
                      stock, layers, door)
    supply, heights, headings, pallets = choose_pallets(lengths, slots, y, travel_z)
    drop = choose_drop_spot(slots, pallets, y, travel_z)
    stock = tuple((sx, sy, sz, p.yaw, BRICK_LENGTH) for p in pallets for sx, sy, sz in p.stock)
    return Layout(columns, rows, x, y, yaw, bond, tuple(slots), supply, travel_z,
                  shape, depth, radius, lengths, supply_spacing, opening, step, (),
                  supply_style, pallets, heights, headings, drop, robot_side=robot_side,
                  stock=stock, door=door)


def bool_value(v):
    if isinstance(v, str):
        return v.strip().lower() not in ('false', '0', 'no', 'off', 'open', '')
    return bool(v)


MAX_SUPPLY_RETRIES = 20  # robot positions ruled out for want of supply room
WORK_CELL_SUPPLY = 4.3   # m: pallets and heaps stay within this (barrier at 4.4)


def _outside_cell(half=WORK_CELL_SUPPLY, far=30.0):
    """Four strips round the work cell where no supply may go."""
    return [((half, -far), (far, -far), (far, far), (half, far)),
            ((-far, -far), (-half, -far), (-half, far), (-far, far)),
            ((-far, half), (far, half), (far, far), (-far, far)),
            ((-far, -far), (far, -far), (far, -half), (-far, -half))]


class _NoSupplyRoom(Exception):
    """No room for the supply beside robot position `station` at `spot`."""

    def __init__(self, station, spot, reason):
        super().__init__(str(reason))
        self.station, self.spot, self.reason = station, spot, reason


def _plan_custom(points, closed, rows, bond, door, door_wall, spares, supply_spacing,
                 supply_style, doors=None, plan_text=''):
    """Layout for a custom shape: the slots (custom_slots), the robot
    positions to build it from (stations.plan_stations) and a supply beside
    every position for the bricks laid from there."""
    from brick_arm import stations as st      # stations imports this module
    door = _whole_number('wall_door', door, 0, MAX_COLUMNS)
    door_wall = _whole_number('door_wall', door_wall or DEFAULT_DOOR_WALL, 1, CUSTOM_MAX_POINTS)
    pts = custom_geometry(points, closed)
    if supply_style == 'grid':
        raise LayoutError('a custom shape needs supply_style:=tray (bricks on the robot), '
                          'pallet or pile (a supply beside every robot position)')
    doors = parse_doors(doors) if doors else ([(door_wall, door, -1.0)] if door else [])
    slots = custom_slots(pts, closed, rows, bond, doors=doors)
    if doors:
        door, door_wall = doors[0][1], doors[0][0]
    for i, a in enumerate(slots):
        ca = rect_corners(a.x, a.y, a.yaw, a.length, BRICK_WIDTH, -JOINT_GAP * 0.3)
        for b in slots[i + 1:]:
            if b.course == a.course and rects_overlap(
                    ca, rect_corners(b.x, b.y, b.yaw, b.length, BRICK_WIDTH, -JOINT_GAP * 0.3)):
                raise LayoutError(f'pieces {a.column + 1} and {b.column + 1} of course '
                                  f'{a.course + 1} would overlap')
    tipping = support_problem(slots)
    if tipping:
        raise LayoutError(f'course {tipping.course + 1}, piece {tipping.column + 1} would '
                          f'not rest safely on the course below')
    clash = finger_clash(slots)
    if clash:
        a, b = clash
        raise LayoutError(f'the gripper fingers would hit course {b.course + 1}, piece '
                          f'{b.column + 1} while laying piece {a.column + 1}')
    if supply_style == 'tray':
        return _plan_custom_tray(slots, pts, closed, rows, bond, door, door_wall, doors, spares,
                                 supply_spacing, plan_text)
    top_place = resting_height(rows - 1) + PLACE_CLEARANCE
    per_station_max = len(slots) + spares
    full = sum(1 for t in slots if piece_kind(t.length) == 'full') + spares
    if supply_style == 'pallet':
        supply_top = pallet_top_z((BRICK_LENGTH,) * min(per_station_max, full))
    else:
        # Each robot position gets its own heap; the swing height must clear
        # the tallest heap there can be (a position whose bricks need more
        # than one heap is refused when its heap is chosen).
        heap = heap_size(heap_need(full))
        if heap is not None:
            layers = 1 + max(b[3] for b in heap[2])
        else:
            layers = max(1 + max(b[3] for b in heap_bricks(r, k))
                         for r in range(2, 10) for k in range(2, 6))
        supply_top = heap_layer_z(min(layers, HEAP_MAX_LAYERS) - 1)
    travel_z = max(supply_top, top_place) + LIFT
    poly = pts if closed else None
    # Robot positions, then a supply beside each; a position with no room
    # for its supply is ruled out and the positions are chosen again.
    base_slots, banned = slots, []
    for _ in range(MAX_SUPPLY_RETRIES + 1):
        try:
            stations, slot_station, order, paths = st.plan_stations(
                base_slots, travel_z, poly, exclude=banned)
            # Build order: station by station; renumber the pieces of each course.
            slots = [base_slots[i] for i in order]
            slot_station = [slot_station[i] for i in order]
            counter = {}
            renum = []
            for t in slots:
                renum.append(replace(t, column=counter.get(t.course, 0)))
                counter[t.course] = counter.get(t.course, 0) + 1
            slots = renum
            corridor = st.corridor_rects(stations, paths)
            n_st = len(stations)
            supply, heights, headings, lengths, supply_station = [], [], [], [], []
            pallets, stock, heaps, avoid = [], [], [], []
            layers = 0
            for k, (bx, by) in enumerate(stations):
                mine = [t for t, si in zip(slots, slot_station) if si == k]
                if not mine:
                    continue
                extra = spares // n_st + (1 if k < spares % n_st else 0)
                lens = tuple(t.length for t in mine) + (BRICK_LENGTH,) * extra
                local = [replace(t, x=t.x - bx, y=t.y - by) for t in slots]
                # Keep clear: the whole structure, where the base drives, and the
                # supplies of the other stations.
                others = [tuple((px - bx, py - by) for px, py in r) for r in corridor
                          if math.dist(_rect_centre(r), (bx, by)) > 1e-6] + \
                         [tuple((px - bx, py - by) for px, py in r) for r in avoid]
                # The supply stays inside the safety barrier (the work cell).
                others += [tuple((px - bx, py - by) for px, py in r) for r in _outside_cell()]
                if closed and not inside_polygon(bx, by, pts):
                    # Bricks are delivered outside a house, never inside it -
                    # unless the robot builds from inside (version 11): then
                    # its bricks are put inside with it, clear of its way out.
                    others.append(tuple((px - bx, py - by) for px, py in _hull(list(pts))))
                offset = len(lengths)
                try:
                    if supply_style == 'pallet':
                        xy, zs, yaws, pals = choose_pallets(lens, local, 0.0, travel_z, others)
                        for q in pals:
                            pallets.append(replace(
                                q, x=round(q.x + bx, 4), y=round(q.y + by, 4),
                                bricks=tuple(n + offset for n in q.bricks),
                                spots=tuple((round(a + bx, 4), round(b + by, 4), c)
                                            for a, b, c in q.spots),
                                stock=tuple((round(a + bx, 4), round(b + by, 4), c)
                                            for a, b, c in q.stock)))
                            avoid.append(tuple((px + bx, py + by)
                                               for px, py in q.corners(PALLET_GAP)))
                            stock += [(round(a + bx, 4), round(b + by, 4), c, q.yaw, BRICK_LENGTH)
                                      for a, b, c in q.stock]
                    else:
                        xy, yaws, zs, centre, hs, left, nl = choose_pile(lens, local, 0.0, travel_z,
                                                                         avoid=others)
                        layers = max(layers, nl)
                        heaps += [(round(a + bx, 4), round(b + by, 4)) for a, b in hs]
                        stock += [(round(a + bx, 4), round(b + by, 4), c, d, e)
                                  for a, b, c, d, e in left]
                        for (a, b), yaw_, length in zip(xy, yaws, lens):
                            avoid.append(tuple((px + bx, py + by) for px, py in
                                               _pile_body(a, b, yaw_, length, HEAP_CLEAR)))
                        for a, b, c, d, e in left:
                            avoid.append(tuple((px + bx, py + by) for px, py in
                                               _pile_body(a, b, d, e, HEAP_CLEAR)))
                except ReachError as exc:
                    raise _NoSupplyRoom(k, (bx, by), exc) from None
                supply += [(round(a + bx, 4), round(b + by, 4)) for a, b in xy]
                heights += list(zs)
                headings += list(yaws)
                lengths += list(lens)
                supply_station += [k] * len(lens)
            break
        except _NoSupplyRoom as fail:
            last = fail
            banned.append(fail.spot)
    else:
        raise ReachError(f'robot position {last.station + 1} at ({last.spot[0]:.2f}, '
                         f'{last.spot[1]:.2f}): {last.reason}')
    # Number the bricks as for every other shape: slot i's own brick is i + 1
    # (the stations' bricks in their slots' order), the spares after them.
    count = len(slots)
    order_new, k_spare = {}, 0
    for old, si in enumerate(supply_station):
        first = sum(1 for t in slot_station if t < si)
        mine = slot_station.count(si)
        start = supply_station.index(si)
        local = old - start
        if local < mine:
            order_new[old + 1] = first + local + 1
        else:
            k_spare += 1
            order_new[old + 1] = count + k_spare
    inv = sorted(order_new, key=order_new.get)          # new number -> old number

    def remap(seq):
        return tuple(seq[n - 1] for n in inv)
    supply, heights, headings = remap(supply), remap(heights), remap(headings)
    lengths, supply_station = remap(lengths), remap(supply_station)
    pallets = [replace(q, bricks=tuple(order_new[n] for n in q.bricks)) for q in pallets]
    b0 = stations[0]
    local0 = [replace(t, x=t.x - b0[0], y=t.y - b0[1])
              for t, si in zip(slots, slot_station) if si == 0]
    drop = choose_drop_spot(local0, [replace(q, x=q.x - b0[0], y=q.y - b0[1])
                                     for q in pallets], 0.0, travel_z)
    drop = (round(drop[0] + b0[0], 4), round(drop[1] + b0[1], 4)) if drop else ()
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    walls = len(pts) if closed else len(pts) - 1
    lay = Layout(walls, rows, round(cx, 4), round(cy, 4), 0.0, bond, tuple(slots),
                 tuple(supply), travel_z, 'custom', 0, 0.0, tuple(lengths), supply_spacing, 0,
                 0.0, (), supply_style, tuple(pallets), tuple(heights), tuple(headings), drop,
                 heaps[0] if heaps else (), tuple(heaps), DEFAULT_ROBOT_SIDE, tuple(stock),
                 layers, door)
    return replace(lay, points=tuple(pts), closed=closed, door_wall=door_wall if door else 0,
                   doors=tuple(doors),
                   plan=plan_encode(plan_decode(plan_text)) if plan_text else '',
                   stations=tuple(stations), station_paths=tuple(paths),
                   slot_station=tuple(slot_station), supply_station=tuple(supply_station))


def _plan_custom_tray(slots, pts, closed, rows, bond, door, door_wall, doors, spares,
                      supply_spacing, plan_text):
    """Version 13: a custom shape built with the bricks on the robot's tray.
    The robot positions are chosen for the structure alone (no room is
    needed for bricks beside them). Bricks 1..tray_capacity() (the first
    to be laid) start on the tray with the robot at its start position; the
    rest wait on the delivery pallets outside the barrier."""
    from brick_arm import stations as st      # stations imports this module
    top_place = resting_height(rows - 1) + PLACE_CLEARANCE
    travel_z = max(tray_top_z(), top_place) + LIFT
    poly = pts if closed else None
    stations, slot_station, order, paths = st.plan_stations(slots, travel_z, poly)
    slots = [slots[i] for i in order]
    slot_station = [slot_station[i] for i in order]
    counter, renum = {}, []
    for t in slots:
        renum.append(replace(t, column=counter.get(t.course, 0)))
        counter[t.course] = counter.get(t.course, 0) + 1
    slots = renum
    # Brick i + 1 is slot i's own brick (as for every other shape), spares last.
    lengths = [t.length for t in slots] + [BRICK_LENGTH] * spares
    count = len(lengths)
    first = list(range(1, min(tray_capacity(), count) + 1))
    spots = tray_spots(first)
    cells = tray_cells()
    sx, sy = st.START
    supply, heights, headings = [None] * count, [0.0] * count, [0.0] * count
    for n, k in spots.items():
        dx, dy, z = cells[k]
        supply[n - 1] = (round(sx + dx, 4), round(sy + dy, 4))
        heights[n - 1], headings[n - 1] = z, TRAY_YAW
    pallets = depot_pallets(list(range(len(first) + 1, count + 1)), lengths)
    for p in pallets:
        for n, (x, y, z) in zip(p.bricks, p.spots):
            supply[n - 1], heights[n - 1] = (x, y), z
    last = len(stations) - 1
    supply_station = [slot_station[n - 1] if n <= len(slots) else last
                      for n in range(1, count + 1)]
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    walls = len(pts) if closed else len(pts) - 1
    lay = Layout(walls, rows, round(cx, 4), round(cy, 4), 0.0, bond, tuple(slots),
                 tuple(supply), travel_z, 'custom', 0, 0.0, tuple(lengths), supply_spacing, 0,
                 0.0, (), 'tray', tuple(pallets), tuple(heights), tuple(headings), (),
                 (), (), DEFAULT_ROBOT_SIDE, (), 0, door)
    return replace(lay, points=tuple(pts), closed=closed, door_wall=door_wall if door else 0,
                   doors=tuple(doors),
                   plan=plan_encode(plan_decode(plan_text)) if plan_text else '',
                   stations=tuple(stations), station_paths=tuple(paths),
                   slot_station=tuple(slot_station), supply_station=tuple(supply_station),
                   tray=tuple(sorted(first, key=spots.get)))


def _rect_centre(r):
    return (sum(p[0] for p in r) / len(r), sum(p[1] for p in r) / len(r))


PLAN_KEYS = ('columns', 'rows', 'x', 'y', 'yaw_deg', 'bond', 'shape', 'depth', 'radius',
             'spares', 'supply_spacing', 'opening', 'step', 'supply_style', 'robot_side',
             'door', 'brick', 'points', 'closed', 'door_wall', 'doors', 'plan_text')


def _relative_slots(kw):
    """(dx, dy, length) of every slot relative to the centre, at heading 0,
    and the travel height; None if the shape inputs are invalid."""
    shape = SHAPE_ALIASES.get(str(kw['shape']).lower(), str(kw['shape']).lower())
    side = kw.get('robot_side') or DEFAULT_ROBOT_SIDE
    columns = kw.get('columns') or (default_columns(shape, side) if shape in SHAPES
                                    else DEFAULT_COLUMNS)
    rows = kw.get('rows') or SHAPE_ROWS.get(shape, DEFAULT_ROWS)
    try:
        slots = _make_slots(shape, int(columns), int(rows), 0.0, 0.0, 0.0,
                            kw.get('bond', DEFAULT_BOND), kw.get('depth') or 0,
                            kw.get('radius', DEFAULT_RADIUS), kw.get('opening', DEFAULT_OPENING),
                            _step(kw.get('step', DEFAULT_STEP)), kw.get('door', DEFAULT_DOOR))[0]
    except (LayoutError, KeyError, ValueError):
        return None
    travel_z = resting_height(int(rows) - 1) + PLACE_CLEARANCE + LIFT
    return [(t.x, t.y, t.length) for t in slots], travel_z


def _step(step):
    step = float(step)
    """The default arch step, kept under a quarter brick for small bricks."""
    if abs(step - DEFAULT_STEP) < 1e-9:
        return min(step, math.floor(MAX_STEP / 0.005 + 1e-9) * 0.005)
    return step


def footprint(**kw):
    """Every piece exactly where it was asked for, even out of reach:
    [(x, y, z, yaw, length, ok)], ok False for a piece the gripper can't
    reach or that comes too close to the base. [] if the inputs are invalid.
    Used to show *where you asked* next to where fit() moved it."""
    if kw.get('brick'):
        set_brick(kw['brick'])
    shape = shape_name(kw.get('shape', DEFAULT_SHAPE))
    if shape not in SHAPES:
        return []
    if shape == 'custom':
        # Every piece is built from some robot position: ok = it can be
        # reached from where the robot starts.
        try:
            rows = int(kw.get('rows') or SHAPE_ROWS['custom'])
            points, closed, doors = (kw.get('points') or '', bool_value(kw.get('closed', True)),
                                     kw.get('doors'))
            if kw.get('plan_text'):
                fx, fy = default_centre('custom')
                x, y = centre_value(kw.get('x')), centre_value(kw.get('y'))
                read = text_plan(plan_decode(kw['plan_text']),
                                 (fx if x is None else x, fy if y is None else y))
                points, closed, doors = read['points'], read['closed'], read['doors']
                kw = dict(kw, door=0)
            slots = custom_slots(points, closed, rows, 'running', int(kw.get('door') or 0),
                                 int(kw.get('door_wall') or DEFAULT_DOOR_WALL), doors)
        except (LayoutError, KeyError, ValueError, TypeError):
            return []
        out = []
        for t in slots:
            near, far = reach_band(t.z)
            r = math.hypot(t.x, t.y)
            out.append((t.x, t.y, t.z, t.yaw, t.length,
                        max(near, WALL_MIN_RADIUS + t.length / 2) <= r <= far))
        return out
    try:
        side = robot_side_name(kw.get('robot_side'))
    except LayoutError:
        return []
    columns = kw.get('columns') or default_columns(shape, side)
    rows = kw.get('rows') or SHAPE_ROWS.get(shape, DEFAULT_ROWS)
    try:
        x, y = centre_value(kw.get('x')), centre_value(kw.get('y'))
        dx, dy = default_centre(shape, side)
        x = dx if x is None else x
        y = dy if y is None else y
        slots, _, rho = _make_slots(shape, int(columns), int(rows), x, y,
                                    math.radians(float(kw.get('yaw_deg', DEFAULT_YAW_DEG))),
                                    kw.get('bond', DEFAULT_BOND), kw.get('depth') or 0,
                                    kw.get('radius', DEFAULT_RADIUS),
                                    kw.get('opening', DEFAULT_OPENING),
                                    _step(kw.get('step', DEFAULT_STEP)),
                                    kw.get('door', DEFAULT_DOOR))[:3]
    except (LayoutError, KeyError, ValueError, TypeError):
        return []
    enclosed = shape != 'circle' or ring_problem(x, y, rho, side) is None
    out = []
    for t in slots:
        near, far = reach_band(t.z)
        r = math.hypot(t.x, t.y)
        ok = enclosed and max(near, WALL_MIN_RADIUS + t.length / 2) <= r <= far
        out.append((t.x, t.y, t.z, t.yaw, t.length, ok))
    return out


def _quick_reach_ok(rel, travel_z, cx, cy, yaw_deg):
    """Cheap pre-check for fit(): every slot inside the reach band and clear
    of the base (no supply, no IK)."""
    near0, far0 = reach_band(resting_height(0))
    far = min(far0, reach_band(travel_z)[1]) - 0.01
    c, s_ = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    for dx, dy, length in rel:
        r = math.hypot(cx + c * dx - s_ * dy, cy + s_ * dx + c * dy)
        if not max(near0, WALL_MIN_RADIUS + length / 2) <= r <= far:
            return False
    return True


def fit(**kw):
    """Plan the structure; if it fails only because of *where* it is (out
    of reach, too close to the base, no room for the supply), find the
    nearest centre (and, for walls, a heading) where it can be built.

    Returns (layout, note): note is None if it was built as asked, else a
    sentence saying where it was moved. Raises LayoutError with a full
    explanation (including the most bricks per course that would fit) when
    no position works."""
    kw = {k: v for k, v in kw.items() if k in PLAN_KEYS}
    kw.setdefault('shape', DEFAULT_SHAPE)
    dx, dy = default_centre(kw['shape'], robot_side_name(kw.get('robot_side')))
    x, y = centre_value(kw.get('x')), centre_value(kw.get('y'))
    kw['x'] = dx if x is None else x
    kw['y'] = dy if y is None else y
    kw.setdefault('yaw_deg', DEFAULT_YAW_DEG)
    if shape_name(kw['shape']) == 'custom':
        return plan(**kw), None          # built where it is drawn; the robot moves instead
    try:
        return plan(**kw), None
    except ReachError as exc:
        first = exc
    found = _search_position(kw)
    if found:
        lay, cx, cy, yaw = found
        turned = (f', turned to {yaw:g} deg' if abs(yaw - kw['yaw_deg']) > 1e-6
                  and lay.shape != 'circle' else '')
        return lay, (f'{first}. Moved the centre to ({cx:g}, {cy:g}){turned}, the nearest '
                     f'place where the arm can build it')
    if isinstance(first, PileRoomError):    # the message says: smaller, or pallets
        raise LayoutError(f'{first} (no other place within reach has room either)') from None
    raise LayoutError(f'{first}. {_size_hint(kw)}') from None


def _search_position(kw, max_plans=12):
    x0, y0, yaw0 = float(kw['x']), float(kw['y']), float(kw['yaw_deg'])
    rel = _relative_slots(kw)
    if rel is None:
        return None
    rel, travel_z = rel
    shape = shape_name(kw['shape'])
    rho = math.hypot(rel[0][0], rel[0][1]) if shape == 'circle' else 0
    outside = kw.get('robot_side') == 'outside'
    cands = []
    far = reach_band(resting_height(0))[1]    # centres within the reach, 5 cm grid
    steps = int(far / 0.05) + 1
    for i in range(0, steps + 1):
        for j in range(-steps, steps + 1):
            cx, cy = round(i * 0.05, 3), round(j * 0.05, 3)
            for sx in ((1, -1) if i else (1,)):
                px = round(sx * cx, 3)
                if math.hypot(px, cy) > far:
                    continue
                if shape == 'circle' and ring_problem(px, cy, rho,
                                                      'outside' if outside else 'inside'):
                    continue                  # the robot must stay on its side of the ring
                yaws = [yaw0]
                if shape not in ('circle',):
                    tangent = math.degrees(math.atan2(cy, px)) + 90.0
                    tangent = round((tangent + 90) % 180 - 90, 1)
                    if abs(((tangent - yaw0) + 90) % 180 - 90) > 1:
                        yaws.append(tangent)
                for k, yaw in enumerate(yaws):
                    cost = math.hypot(px - x0, cy - y0) + 0.4 * k
                    cands.append((cost, px, cy, yaw))
    cands.sort()
    tried = 0
    for _, cx, cy, yaw in cands:
        if not _quick_reach_ok(rel, travel_z, cx, cy, 0.0 if shape == 'circle' else yaw):
            continue
        trial = dict(kw, x=cx, y=cy, yaw_deg=yaw)
        tried += 1
        try:
            return plan(**trial), cx, cy, yaw
        except LayoutError:
            if tried >= max_plans:
                return None
    return None


def _size_hint(kw):
    """Sentence on the biggest version of this structure that fits."""
    shape = SHAPE_ALIASES.get(str(kw['shape']).lower(), str(kw['shape']).lower())
    side = kw.get('robot_side') or DEFAULT_ROBOT_SIDE
    columns = kw.get('columns') or default_columns(shape, side)
    low = (circle_min_columns(side) if shape == 'circle' else 4 if shape == 'arch'
           else 2 if shape in ('box', 'rectangle') else 1)
    for c in range(int(columns) - 1, low - 1, -1):
        found = _search_position(dict(kw, columns=c), max_plans=4)
        if found:
            lay, cx, cy, yaw = found
            unit = {'circle': 'bricks round the circle', 'box': 'bricks per side',
                    'rectangle': 'bricks along the long sides'}.get(shape, 'bricks per course')
            return (f'No position within reach works for {columns} {unit}; the most that '
                    f'fits is {c} (for example centred at ({cx:g}, {cy:g})'
                    + (f', heading {yaw:g} deg' if shape != 'circle' else '') + '), or use '
                    'fewer courses or spares')
    return 'No position within reach works; make it smaller'


def describe(lay):
    whole = sum(1 for s in lay.slots if not s.is_half)
    halves = sum(1 for s in lay.slots if abs(s.length - HALF_LENGTH) < 1e-6)
    cuts = lay.count - whole - halves
    pieces = f'{whole} whole'
    if halves:
        pieces += f' + {halves} halves'
    if cuts:
        pieces += f' + {cuts} cut'
    size = {
        'straight': f'{lay.columns} wide, {lay.wall_length:.3f} m long',
        'curve': f'{lay.columns} bricks along an arc of radius {lay.radius:.3f} m',
        'circle': (f'{lay.columns} bricks round, radius {lay.radius:.3f} m, robot '
                   f'{lay.robot_side} the ring'),
        'box': f'{lay.columns} x {lay.depth} bricks',
        'rectangle': f'{lay.columns} x {lay.depth} bricks',
        'arch': (f'{lay.columns} wide (front view) with a stepped arch opening '
                 f'{lay.opening} brick{"s" if lay.opening != 1 else ""} wide, stepping in '
                 f'{lay.step * 100:.1f} cm a course'),
        'room': (f'{lay.columns} x {lay.depth} bricks with a doorway {lay.door} brick'
                 f'{"s" if lay.door != 1 else ""} ({door_width(lay.door):.2f} m) wide'),
        'custom': (f'{"closed" if lay.closed else "open"}, {lay.columns} walls through '
                   f'{len(lay.points)} corners'
                   + (f', a doorway {lay.door} brick{"s" if lay.door != 1 else ""} '
                      f'({door_width(lay.door):.2f} m) wide in wall {lay.door_wall}'
                      if lay.door and len(lay.doors) <= 1 else '')
                   + (f', {len(lay.doors)} doorways' if len(lay.doors) > 1 else '')
                   + (' (from a text plan)' if lay.plan else '')
                   + (f', built from {len(lay.stations)} robot positions'
                      if len(lay.stations) > 1 else '')),
    }[lay.shape]
    if lay.shape in ('box', 'rectangle') and lay.bond == 'stack':
        size += ' (all whole bricks, butt-jointed corners)'
    spare = f', {lay.spares} spare' if lay.spares else ''
    return (f'{lay.shape} ({lay.bond} bond) {size} x {lay.rows} high: '
            f'{lay.bricks_used:g} bricks ({pieces}, {lay.count} pieces{spare}), '
            f'{lay.wall_height:.3f} m high, centre ({lay.wall_x:.3f}, {lay.wall_y:.3f}), '
            f'yaw {math.degrees(lay.wall_yaw):.1f} deg, '
            + (f'supply on {len(lay.pallets)} pallet{"s" if len(lay.pallets) != 1 else ""}'
               if lay.pallets else f'supply in a {lay.heap_layers}-layer heap'
               if lay.supply_style == 'pile'
               else f'supply spacing {lay.supply_spacing:.2f} m'))


def _grid_text(zones, name):
    parts = [f'{z.rows} row{"s" if z.rows != 1 else ""} x {z.columns} column'
             f'{"s" if z.columns != 1 else ""}' for z in zones if z.name == name]
    return ' + '.join(parts)


def _pallet_text(p):
    stock = f' + {len(p.stock)} stock under them' if p.stock else ''
    return (f'pallet at ({p.x:.2f}, {p.y:.2f}), {len(p.bricks)} in use{stock}, {p.layers} '
            f'layer{"s" if p.layers != 1 else ""}')


def brick_report(lay):
    """How many full and half bricks the structure needs, where they wait,
    the brick in use and how the courses are bonded, as lines of text."""
    return [f'Brick: {BRICK.label()}'] + _supply_report(lay) + bond_report(lay)


def half_brick_places(lay):
    """{'end': n, 'jamb': n, 'run': n}: where the half bricks are. 'end' =
    at a free (stopped) end of a wall, 'jamb' = beside a doorway, 'run' =
    inside a wall whose length isn't a whole number of bricks."""
    out = {'end': 0, 'jamb': 0, 'run': 0}
    halves = [s for s in lay.slots if piece_kind(s.length) == 'half']
    if not halves:
        return out
    by_course = {}
    for s in lay.slots:
        by_course.setdefault(s.course, []).append(s)

    def end_points(s):
        ux, uy = math.cos(s.yaw), math.sin(s.yaw)
        h = s.length / 2 + JOINT_GAP / 2
        return (s.x + ux * h, s.y + uy * h), (s.x - ux * h, s.y - uy * h)

    def touches(p, s):
        """Another piece of the course meets point p (end to end or side on)."""
        for t in by_course[s.course]:
            if t is s:
                continue
            body = rect_corners(t.x, t.y, t.yaw, t.length, BRICK_WIDTH, JOINT_GAP)
            if _inside(p[0], p[1], body):
                return True
        return False
    door_mid = None
    if lay.door and lay.shape == 'room':
        door_mid = (lay.wall_x, lay.wall_y)
    for s in halves:
        a, b = end_points(s)
        if touches(a, s) and touches(b, s):
            out['run'] += 1
        elif lay.door and (lay.shape in ('room', 'custom')) and _near_door(lay, s, door_mid):
            out['jamb'] += 1
        else:
            out['end'] += 1
    return out


def _near_door(lay, s, door_mid):
    """True if half brick s is at a doorway's side."""
    reach = door_width(lay.door) / 2 + HALF_LENGTH + 0.02
    if lay.shape == 'custom' and lay.points:
        pts = list(lay.points)
        segs = list(zip(pts, pts[1:] + (pts[:1] if lay.closed else [])))
        for wall_no, count, at in (lay.doors or [(lay.door_wall, lay.door, -1.0)]):
            a, b = segs[wall_no - 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            u = ((s.x - a[0]) * dx + (s.y - a[1]) * dy) / length
            v = abs((s.x - a[0]) * dy - (s.y - a[1]) * dx) / length
            mid = length / 2 if at < 0 else at
            reach = door_width(count) / 2 + HALF_LENGTH + 0.02
            if v < BRICK_WIDTH and abs(u - mid) < reach + BRICK_LENGTH:
                return True
        return False
    if door_mid is None:
        return False
    return True


def bond_report(lay):
    """How the courses are tied together: corner interlocking and where the
    half bricks go, as lines of text."""
    lines = []
    if lay.bond == 'stack':
        return ['Bond: stack bond, every brick straight above the one below (no overlap)']
    corners = lay.shape in ('box', 'rectangle', 'room', 'custom')
    if corners and BRICK.interlocks:
        lines.append('Bond: running bond, joints half a brick apart in every course; at '
                     'every corner the two walls interlock (one runs through to the outside '
                     'face, the next course the other), and the brick\'s width + joint is '
                     'half its length + joint, so the corners need no cut bricks')
    elif corners:
        lines.append(f'Bond: running bond with interlocked corners; this brick\'s width + '
                     f'joint ({(BRICK_WIDTH + JOINT_GAP) * 1000:.0f} mm) is not half its length '
                     f'+ joint ({(BRICK_LENGTH + JOINT_GAP) * 500:.1f} mm), so pieces next to '
                     f'the corners are cut to fit')
    else:
        lines.append('Bond: running bond, every second course moved half a brick')
    places = half_brick_places(lay)
    words = []
    if places['end']:
        words.append(f'{places["end"]} at the ends of the walls (stopped ends)')
    if places['jamb']:
        words.append(f'{places["jamb"]} beside the doorway'
                     f'{"s" if len(lay.doors) > 1 else ""} (the jambs)')
    if places['run']:
        words.append(f'{places["run"]} inside a wall that is not a whole number of bricks '
                     f'long')
    if words:
        lines.append('  half bricks go only where a whole brick can\'t: ' + '; '.join(words))
    elif corners:
        lines.append('  no half bricks: every piece is a whole brick')
    if lay.cut_count:
        lines.append(f'  {lay.cut_count} piece(s) are cut to their own length'
                     + (' (the arch steps)' if lay.shape == 'arch' else ''))
    return lines


def station_report(lay):
    """Where the robot stands to build the structure, as lines of text
    (nothing when one place is enough)."""
    if len(lay.stations) < 2:
        return []
    lines = [f'Robot positions: this structure is built from {len(lay.stations)} places '
             f'(the base drives on its wheels at up to 200 mm/s):']
    here = (0.0, 0.0)
    for k, (x, y) in enumerate(lay.stations):
        n = lay.slot_station.count(k)
        bricks = sum(1 for i in range(lay.supply_count) if lay.station_of_supply(i + 1) == k)
        if k == 0 and math.dist((x, y), here) < 1e-6:
            how = 'where it starts'
        else:
            legs, at = [], here
            for q in (lay.station_paths[k] if k < len(lay.station_paths) else ((x, y),)):
                if math.dist(at, q) > 1e-6:
                    legs.append(f'{_side(at, q)} {math.dist(at, q):.2f} m')
                at = q
            how = 'move ' + ', then '.join(legs)
        lines.append(f'  {k + 1}. ({x:.2f}, {y:.2f}) - {how}: lays {n} pieces, from '
                     f'{bricks} bricks delivered beside it')
        here = (x, y)
    lines.append('  when it has built everything it can reach it stops and asks to be moved '
                 '(MOVE THE ROBOT ... in the log, an alert in the GUI); after the move it '
                 'carries on by itself')
    return lines


def _side(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    if abs(dx) >= abs(dy):
        return 'right (+x)' if dx > 0 else 'left (-x)'
    return 'forward (+y)' if dy > 0 else 'back (-y)'


def _supply_report(lay):
    if lay.pallets:
        full = ' + '.join(_pallet_text(p) for p in lay.pallets if p.name == 'full')
        half = ' + '.join(_pallet_text(p) for p in lay.pallets if p.name == 'half')
        lines = ['Bricks for this structure:',
                 f'  full bricks : {lay.full_count:3d}' + (f'   ({full})' if full else ''),
                 f'  half bricks : {lay.half_count:3d}' + (
                     f'   ({half})' if half and lay.half_count else '')]
        if lay.cut_count:
            where = 'on the same pallet' if lay.half_count else half
            lines.append(f'  cut pieces  : {lay.cut_count:3d}   ({where}; '
                         f'each is cut to its own length)')
        if lay.spares:
            lines.append(f'  spare bricks: {lay.spares:3d}   (whole, under the bricks in use)')
        stock = (f'; {len(lay.stock)} more whole bricks of stock under them (not used)'
                 if lay.stock else '')
        lines.append(f'  supply total: {lay.supply_count:3d} pieces on full pallets, the arm '
                     f'takes the top brick first{stock}')
        return lines
    if lay.supply_style == 'pile':
        cx, cy = lay.pile_centre
        lines = ['Bricks for this structure:',
                 f'  full bricks : {lay.full_count:3d}',
                 f'  half bricks : {lay.half_count:3d}']
        if lay.cut_count:
            lines.append(f'  cut pieces  : {lay.cut_count:3d}   (each cut to its own length)')
        if lay.spares:
            lines.append(f'  spare bricks: {lay.spares:3d}   (whole)')
        group = (f'; half bricks and cut pieces lie flat beside it round '
                 f'({lay.pile_heaps[1][0]:.2f}, {lay.pile_heaps[1][1]:.2f})'
                 if len(lay.pile_heaps) > 1 else '')
        lines.append(f'  supply total: {lay.supply_count:3d} pieces; the whole bricks are the '
                     f'top of a {lay.heap_layers}-layer heap round ({cx:.2f}, {cy:.2f}) with '
                     f'{len(lay.stock)} bricks of stock under them{group}')
        lines.append('                each layer is turned 90 deg to the one below and every '
                     'brick lies a little off line; the arm measures each brick\'s position '
                     'and angle and turns the gripper to match')
        return lines
    full_grid = _grid_text(lay.zones, 'full')
    half_grid = _grid_text(lay.zones, 'half')
    lines = ['Bricks for this structure:',
             f'  full bricks : {lay.full_count:3d}' + (
                 f'   (BLUE supply area, {full_grid})' if full_grid else ''),
             f'  half bricks : {lay.half_count:3d}' + (
                 f'   (ORANGE supply area, {half_grid})' if half_grid else '')]
    if lay.cut_count:
        lines.append(f'  cut pieces  : {lay.cut_count:3d}   (also in the ORANGE area; '
                     f'each is cut to its own length)')
    if lay.spares:
        lines.append(f'  spare bricks: {lay.spares:3d}   (whole, in the BLUE area)')
    lines.append(f'  supply total: {lay.supply_count:3d} pieces, laid out in rows and '
                 f'columns {lay.supply_spacing:.2f} m apart')
    return lines


def add_arguments(p):
    """The structure inputs as command-line options (shared with wall_input)."""
    p.add_argument('--shape', default=DEFAULT_SHAPE, choices=SHAPES, help='what to build')
    p.add_argument('--columns', type=int, default=0,
                   help='bricks per course along the main run (0 = shape default)')
    p.add_argument('--rows', type=int, default=0, help='courses high (0 = shape default)')
    p.add_argument("--depth", type=int, default=0,
                   help='rectangle: bricks along the short sides')
    p.add_argument('--radius', type=float, default=DEFAULT_RADIUS,
                   help='curve: bend radius in m (> 0 bends round the robot)')
    p.add_argument('--x', type=centre_value, default=None,
                   help=f'centre x (m; default {DEFAULT_X:g}, circle 0 = round the robot; '
                        f'outside the ring {DEFAULT_X:g})')
    p.add_argument('--y', type=centre_value, default=None,
                   help=f'centre y (m; default {DEFAULT_Y:g}, circle 0)')
    p.add_argument('--yaw', type=float, default=DEFAULT_YAW_DEG, help='direction (deg)')
    p.add_argument('--bond', default=DEFAULT_BOND, choices=BONDS, help='course pattern')
    p.add_argument('--spares', type=int, default=DEFAULT_SPARES, help='spare whole bricks')
    p.add_argument('--supply-style', default=DEFAULT_SUPPLY_STYLE, choices=SUPPLY_STYLES,
                   help='bricks on full pallets, a criss-cross heap on the ground, or one '
                        'per spot in a grid')
    p.add_argument('--robot-side', default=DEFAULT_ROBOT_SIDE, choices=ROBOT_SIDES,
                   help='circle: the robot stands inside the ring (default) or outside it')
    p.add_argument('--supply-spacing', type=float, default=SUPPLY_PITCH,
                   help='grid style: supply bricks centre to centre (m)')
    p.add_argument('--opening', type=int, default=DEFAULT_OPENING,
                   help='arch: opening at the bottom, in bricks')
    p.add_argument('--step', type=float, default=DEFAULT_STEP,
                   help='arch: how far each course steps in (m)')
    p.add_argument('--door', type=int, default=DEFAULT_DOOR,
                   help='room: doorway width in bricks')


def plan_from_args(a):
    return plan(a.columns, a.rows, a.x, a.y, a.yaw, a.bond, a.shape, a.depth,
                a.radius, a.spares, a.supply_spacing, a.opening, a.step, a.supply_style,
                a.robot_side, a.door)


def main(argv=None):
    p = argparse.ArgumentParser(description='Preview a brick structure layout.')
    add_arguments(p)
    a = p.parse_args(argv)
    try:
        lay = plan_from_args(a)
    except LayoutError as exc:
        print(f'cannot build this structure: {exc}')
        return 1
    print(describe(lay))
    print('\n'.join(brick_report(lay)))
    for n in range(1, lay.supply_count + 1):
        sx, sy, sz, _ = lay.supply_pose(n)
        length = lay.piece_length(n)
        if n > lay.count:
            print(f'  brick {n:2d} (spare): supply ({sx:6.3f}, {sy:6.3f}, {sz:.3f})')
            continue
        s = lay.slots[n - 1]
        print(f'  brick {n:2d} ({length * 100:4.1f} cm): supply ({sx:6.3f}, {sy:6.3f}, '
              f'{sz:.3f}) -> '
              f'course {s.course + 1}, piece {s.column + 1} ({s.x:6.3f}, {s.y:6.3f}, '
              f'{s.z:.4f}) heading {math.degrees(s.yaw) % 180:5.1f} deg')
    return 0


set_brick(DEFAULT_BRICK)


if __name__ == '__main__':
    raise SystemExit(main())
