"""Version 13: read a picture of a house's floor plan into a custom shape.

An architect's or estate agent's floor plan (a PNG or JPEG like
docs/samples/smallhouse01.jpg) shows the walls as thick black lines, with
thin lines for windows, door swings, furniture, text and dimension lines.
This module finds:

  outline   the outer walls, as the corner points of their centre line
            (every wall along x or y, square corners), for layout's custom
            shape: at most layout.CUSTOM_MAX_POINTS corners;
  doors     every doorway in the outer walls: a gap in the thick wall with
            nothing drawn across it ("wall:bricks:centre" for custom_doors).
            A gap with thin lines across it is a window and is built as wall;
  guides    the inside walls, as straight lines (shown on the map as a guide;
            they are not built yet).

A picture has no scale of its own, so `longest` says how long the longest
side of the house is in metres (DEFAULT_LONGEST if not given: as big as fits
the work cell). The outline is centred on the site's middle.

read_floor_plan(path, longest) -> FloorPlan, or raises FloorPlanError (a
layout.LayoutError) saying what is wrong.
"""

import math
import os
from dataclasses import dataclass

from brick_arm import layout

PICTURE_TYPES = ('.png', '.jpg', '.jpeg', '.bmp', '.gif')
FILE_DIALOG_TYPES = (('Floor plan picture', '*.png *.jpg *.jpeg *.bmp *.gif'),
                     ('Every file', '*'))
MAX_FILE_BYTES = 20 * 1024 * 1024
WORK_PIXELS = 1000          # the picture is scaled to at most this many pixels a side
DARK = 110                  # grey level (0-255) below which a pixel is ink
MIN_LONGEST, MAX_LONGEST = 2.0, 8.1    # m: the house must fit inside the barrier
DEFAULT_LONGEST = MAX_LONGEST
THIN_SHARE = 0.6            # a line thinner than this share of a wall is not a wall
MAX_GAP = 2.0               # m: a wider gap in a wall line is open, not a doorway
STEP_TOLERANCE = 1.5        # wall thicknesses: smaller steps in the outline are ironed out
WINDOW_INK = 0.6            # share of a gap with ink across it: a window, not a doorway
MIN_GUIDE = 2.5             # wall thicknesses: shorter inside wall pieces are left out


class FloorPlanError(layout.LayoutError):
    """A picture that can't be read as a floor plan."""


@dataclass(frozen=True)
class FloorPlan:
    points: tuple            # ((x, y), ...) m: corners of the outer walls' centre line
    doors: tuple             # ((wall no., bricks wide, centre m from the wall's first corner))
    guides: tuple            # (((x1, y1), (x2, y2)), ...) m: inside walls (not built)
    windows: int             # gaps read as windows (built as wall)
    size: tuple              # (width, depth) m
    wall_px: float           # wall thickness found in the picture (pixels, scaled)
    name: str = ''

    def points_text(self):
        return '; '.join(f'{x:g},{y:g}' for x, y in self.points)

    def doors_text(self):
        return layout.doors_text(self.doors)

    def note(self):
        d = len(self.doors)
        return (f'{self.name}: {self.size[0]:.2f} x {self.size[1]:.2f} m, '
                f'{len(self.points)} corners, {d} doorway{"s" if d != 1 else ""}, '
                f'{self.windows} window{"s" if self.windows != 1 else ""} (built as wall), '
                f'{len(self.guides)} inside wall{"s" if len(self.guides) != 1 else ""} '
                f'shown as a guide (not built)')


def _libs():
    try:
        import numpy as np
        from scipy import ndimage
        from PIL import Image
    except ImportError as exc:
        raise FloorPlanError(f'reading a floor plan needs numpy, scipy and Pillow '
                             f'(sudo apt install python3-numpy python3-scipy python3-pil): '
                             f'{exc}') from None
    return np, ndimage, Image


def read_floor_plan(path, longest=0.0):
    """FloorPlan from the picture at `path`; `longest` = the house's longest
    side in metres (0 = DEFAULT_LONGEST)."""
    path = os.path.expanduser(str(path).strip())
    name = os.path.basename(path)
    ext = os.path.splitext(path)[1].lower()
    if ext not in PICTURE_TYPES:
        raise FloorPlanError(f'"{name}": a floor plan must be a picture '
                             f'({" ".join(PICTURE_TYPES)})')
    try:
        n = os.path.getsize(path)
    except OSError:
        raise FloorPlanError(f'no file "{path}"') from None
    if n > MAX_FILE_BYTES:
        raise FloorPlanError(f'"{name}" is {n / 1e6:.0f} MB; the most is '
                             f'{MAX_FILE_BYTES / 1e6:.0f} MB')
    np, _, Image = _libs()
    try:
        with Image.open(path) as im:
            im = im.convert('RGBA')
            bg = Image.new('RGBA', im.size, (255, 255, 255, 255))
            im = Image.alpha_composite(bg, im).convert('L')
            k = WORK_PIXELS / max(im.size)
            if k < 1:
                im = im.resize((max(1, int(im.width * k)), max(1, int(im.height * k))),
                               Image.BILINEAR)
            grey = np.asarray(im, dtype=np.uint8)
    except (OSError, ValueError) as exc:
        raise FloorPlanError(f'"{name}" is not a picture I can open: {exc}') from None
    plan = floor_plan_from_pixels(grey, longest)
    return FloorPlan(plan.points, plan.doors, plan.guides, plan.windows, plan.size,
                     plan.wall_px, name)


def wall_thickness(dark):
    """Thickness (pixels) of the thickest lines that make up a fair share
    of the ink: the walls."""
    np, ndimage, _ = _libs()
    dist = ndimage.distance_transform_edt(dark)
    vals = dist[dark]
    if vals.size == 0:
        raise FloorPlanError('the picture is blank: no lines found')
    return max(1.0, 2.0 * float(np.percentile(vals, 98)))


def floor_plan_from_pixels(grey, longest=0.0):
    """FloorPlan from a grey picture (2-D uint8 array, 0 = black)."""
    np, ndimage, _ = _libs()
    longest = float(longest or DEFAULT_LONGEST)
    if not MIN_LONGEST <= longest <= MAX_LONGEST + 1e-9:
        raise FloorPlanError(f'the longest side must be {MIN_LONGEST:g} to {MAX_LONGEST:g} m '
                             f'(the house must fit inside the safety barrier), not {longest:g}')
    dark = np.asarray(grey) < DARK
    t = wall_thickness(dark)
    # 1. Walls: what is left of the ink after everything thinner than a wall
    # (text, window and door lines, furniture, dimension lines) is removed.
    k = max(2, int(round(THIN_SHARE * t)))
    walls = ndimage.binary_opening(dark, structure=np.ones((k, k), bool))
    lab, count = ndimage.label(walls)
    if count == 0:
        raise FloorPlanError('no walls found: draw the walls as thick dark lines')
    sizes = ndimage.sum(walls, lab, range(1, count + 1))
    walls = np.isin(lab, [i + 1 for i, s in enumerate(sizes) if s >= t * t])
    # 2. The house: the walls with their gaps (doors, windows) bridged along
    # the wall lines, filled in. A gap up to MAX_GAP m (at the scale asked
    # for) is bridged; a wider opening between two walls stays open.
    rows, cols = np.nonzero(walls)
    span = max(rows.max() - rows.min(), cols.max() - cols.min()) + 1
    bridge = max(3, int(MAX_GAP / longest * span))
    pad = bridge + 2
    big = np.pad(walls, pad)
    closed = (ndimage.binary_closing(big, structure=np.ones((1, bridge), bool))
              | ndimage.binary_closing(big, structure=np.ones((bridge, 1), bool)))
    house = ndimage.binary_fill_holes(closed)
    lab, count = ndimage.label(house)
    sizes = ndimage.sum(house, lab, range(1, count + 1))
    house = lab == (int(np.argmax(sizes)) + 1)
    # 3. The outer walls' centre line: the house shrunk by half a wall.
    half = max(1, int(round(t / 2)))
    inner = ndimage.binary_erosion(house, structure=np.ones((2 * half + 1, 2 * half + 1), bool))
    if not inner.any():
        raise FloorPlanError('the house is too small in the picture')
    loop = _outline(inner, np)
    loop = _iron(loop, STEP_TOLERANCE * t)
    if len(loop) < 4:
        raise FloorPlanError('the outer walls do not make a closed shape')
    loop = [(x - pad, y - pad) for x, y in loop]        # back to picture pixels
    # 4. Scale: the longest side to `longest` m, centred on the site.
    xs, ys = [p[0] for p in loop], [p[1] for p in loop]
    px_w, px_h = max(xs) - min(xs), max(ys) - min(ys)
    m_px = longest / max(px_w, px_h)
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2

    def to_m(p):
        return ((p[0] - cx) * m_px, -(p[1] - cy) * m_px)
    pts = _tidy_points([to_m(p) for p in loop])
    if len(pts) > layout.CUSTOM_MAX_POINTS:
        raise FloorPlanError(f'the outer walls have {len(pts)} corners; the most is '
                             f'{layout.CUSTOM_MAX_POINTS}: draw a simpler outline or give a '
                             f'bigger size')
    try:
        layout.custom_geometry(pts, True)
    except layout.LayoutError as exc:
        raise FloorPlanError(f'the outline read from the picture is not a buildable shape: '
                             f'{exc}') from None
    # 5. Doorways and windows: gaps in the thick outer walls.
    doors, windows = [], 0
    band = max(2, int(round(0.75 * t)))
    for a, b in zip(loop, loop[1:] + loop[:1]):
        for g0, g1, ink in _gaps(walls, dark, a, b, band, t, np):
            if ink >= WINDOW_INK:
                windows += 1
                continue
            door = _door_on(pts, to_m(g0), to_m(g1))
            if door is not None:
                doors.append(door)
    # 6. Inside walls (a guide only): the walls away from the outline.
    guides = _guides(walls, loop, t, to_m, np, ndimage)
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return FloorPlan(tuple(pts), tuple(sorted(doors)), tuple(guides), windows,
                     (round(max(xs) - min(xs), 3), round(max(ys) - min(ys), 3)), t)


def _outline(mask, np):
    """Corner points (x = column, y = row, on the pixel corners) of the
    outer boundary of the one shape in `mask`, every edge along x or y."""
    h, w = mask.shape
    m = np.pad(mask, 1)
    core = m[1:-1, 1:-1]
    nxt = {}
    # One directed edge per side of a pixel that borders empty space, all
    # going the same way round (pixel (row y, column x) spans x..x+1, y..y+1).
    for empty, start, end in ((~m[:-2, 1:-1], (1, 0), (0, 0)),      # above
                              (~m[2:, 1:-1], (0, 1), (1, 1)),       # below
                              (~m[1:-1, :-2], (0, 0), (0, 1)),      # left
                              (~m[1:-1, 2:], (1, 1), (1, 0))):      # right
        ys, xs = np.nonzero(core & empty)
        for y, x in zip(ys.tolist(), xs.tolist()):
            nxt.setdefault((x + start[0], y + start[1]), []).append((x + end[0], y + end[1]))
    if not nxt:
        return []
    start = min(nxt)                         # a corner of the outer boundary (leftmost, top)
    loop, p, prev = [start], start, None
    for _ in range(4 * (h + w) * 4 + 10):
        options = nxt.get(p, [])
        if not options:
            break
        if len(options) == 1 or prev is None:
            q = options[0]
        else:                                # a pinch: keep to the outside (turn right)
            d = (p[0] - prev[0], p[1] - prev[1])
            q = max(options, key=lambda o: (d[0] * (o[1] - p[1]) - d[1] * (o[0] - p[0])))
        options.remove(q)
        prev, p = p, q
        if p == start:
            break
        loop.append(p)
    return _merge(loop)


def _merge(loop):
    """Drop points in the middle of a straight run (and repeats)."""
    out = []
    for p in loop:
        if out and p == out[-1]:
            continue
        out.append(p)
    changed = True
    while changed and len(out) > 2:
        changed = False
        for k in range(len(out)):
            a, b, c = out[k - 1], out[k], out[(k + 1) % len(out)]
            if a == b or ((a[0] == b[0] == c[0]) or (a[1] == b[1] == c[1])):
                out.pop(k)
                changed = True
                break
    return out


def _cluster(values, tol):
    """{value: the mean of its cluster} for values within tol of each other."""
    vals = sorted(set(values))
    out, group = {}, []
    for v in vals + [None]:
        if v is not None and group and v - group[-1] <= tol:
            group.append(v)
            continue
        if group:
            mean = sum(group) / len(group)
            for g in group:
                out[g] = mean
        group = [v] if v is not None else []
    return out


def _iron(loop, tol):
    """Iron out steps smaller than `tol` in a rectilinear outline: x values
    of the up-down edges (and y values of the across edges) that are that
    close become one."""
    for _ in range(10):
        n = len(loop)
        if n < 4:
            return loop
        edges = [(loop[k], loop[(k + 1) % n]) for k in range(n)]
        xs = _cluster([a[0] for a, b in edges if a[0] == b[0]], tol)
        ys = _cluster([a[1] for a, b in edges if a[1] == b[1]], tol)
        new = [(xs.get(x, x), ys.get(y, y)) for x, y in loop]
        new = _merge([(round(x, 3), round(y, 3)) for x, y in new])
        if new == loop:
            return new
        loop = new
    return loop


def _tidy_points(pts):
    """Corners on layout.custom_grid() from the first, repeats and points
    in a straight run removed; counter-clockwise, starting at the
    bottom-left corner."""
    g = layout.custom_grid()
    snapped = [(round(round(x / g) * g, 4), round(round(y / g) * g, 4)) for x, y in pts]
    out = _merge(snapped)
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(out, out[1:] + out[:1]))
    if area < 0:
        out.reverse()
    k = min(range(len(out)), key=lambda i: (out[i][1] + out[i][0], out[i][0]))
    return out[k:] + out[:k]


def _gaps(walls, dark, a, b, band, t, np):
    """Gaps in the thick wall along the centre-line edge a -> b (pixels):
    [(start, end, share of the gap with thin ink across it)]."""
    (x0, y0), (x1, y1) = a, b
    n = int(max(abs(x1 - x0), abs(y1 - y0)))
    if n < 2:
        return []
    h, w = walls.shape
    has_wall, has_ink, at = [], [], []
    for i in range(n + 1):
        x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
        r0, r1 = (int(y) - band, int(y) + band + 1) if x0 != x1 else (int(y), int(y) + 1)
        c0, c1 = (int(x) - band, int(x) + band + 1) if y0 != y1 else (int(x), int(x) + 1)
        r0, c0 = max(0, r0), max(0, c0)
        r1, c1 = min(h, r1), min(w, c1)
        if r0 >= r1 or c0 >= c1:
            has_wall.append(True)
            has_ink.append(True)
        else:
            has_wall.append(bool(walls[r0:r1, c0:c1].any()))
            has_ink.append(bool(dark[r0:r1, c0:c1].any()))
        at.append((x, y))
    out, i = [], 0
    while i <= n:
        if has_wall[i]:
            i += 1
            continue
        j = i
        while j <= n and not has_wall[j]:
            j += 1
        # A gap is between two pieces of wall, at least half a wall long.
        if i > 0 and j <= n and j - i >= max(2, t / 2):
            ink = sum(has_ink[i:j]) / (j - i)
            out.append((at[i], at[j - 1], ink))
        i = j
    return out


def _door_on(pts, g0, g1):
    """(wall no., bricks wide, centre) for a doorway from g0 to g1 (m) on
    the outline `pts`, or None if it is on no wall."""
    mid = ((g0[0] + g1[0]) / 2, (g0[1] + g1[1]) / 2)
    width = math.dist(g0, g1)
    best = None
    for k, (a, b) in enumerate(zip(pts, pts[1:] + pts[:1])):
        along_x = abs(b[1] - a[1]) < 1e-9
        if along_x != (abs(g1[1] - g0[1]) <= abs(g1[0] - g0[0])):
            continue
        if along_x:
            lo, hi, off = min(a[0], b[0]), max(a[0], b[0]), abs(mid[1] - a[1])
            inside = lo <= mid[0] <= hi
            centre = abs(mid[0] - a[0])
        else:
            lo, hi, off = min(a[1], b[1]), max(a[1], b[1]), abs(mid[0] - a[0])
            inside = lo <= mid[1] <= hi
            centre = abs(mid[1] - a[1])
        if inside and (best is None or off < best[0]):
            best = (off, k + 1, centre, math.dist(a, b))
    if best is None or best[0] > 0.5:
        return None
    _, wall, centre, length = best
    module = layout.BRICK_LENGTH + layout.JOINT_GAP
    bricks = max(1, int(round(width / module)))
    # keep a brick of wall each side of the doorway
    half = bricks * module / 2
    if length < 2 * module + 2 * half:
        return None
    centre = min(max(centre, module + half), length - module - half)
    return (wall, bricks, round(centre, 3))


def _guides(walls, loop, t, to_m, np, ndimage):
    """Straight pieces of the walls that are not the outer walls, in m."""
    h, w = walls.shape
    outer = np.zeros_like(walls)
    reach = int(round(1.2 * t))
    for a, b in zip(loop, loop[1:] + loop[:1]):
        r0, r1 = int(min(a[1], b[1])) - reach, int(max(a[1], b[1])) + reach + 1
        c0, c1 = int(min(a[0], b[0])) - reach, int(max(a[0], b[0])) + reach + 1
        outer[max(0, r0):max(0, r1), max(0, c0):max(0, c1)] = True
    inside = walls & ~outer
    out = []
    long_ = max(3, int(round(MIN_GUIDE * t)))
    for structure, across in ((np.ones((1, long_), bool), 0), (np.ones((long_, 1), bool), 1)):
        runs = ndimage.binary_opening(inside, structure=structure)
        lab, count = ndimage.label(runs)
        for sl in ndimage.find_objects(lab):
            if sl is None:
                continue
            r0, r1, c0, c1 = sl[0].start, sl[0].stop, sl[1].start, sl[1].stop
            if across == 0:          # along x
                y = (r0 + r1) / 2
                a, b = (c0 - t / 2, y), (c1 + t / 2, y)
            else:
                x = (c0 + c1) / 2
                a, b = (x, r0 - t / 2), (x, r1 + t / 2)
            if math.dist(a, b) < long_:
                continue
            pa, pb = to_m(a), to_m(b)
            out.append(((round(pa[0], 3), round(pa[1], 3)), (round(pb[0], 3), round(pb[1], 3))))
    return out
