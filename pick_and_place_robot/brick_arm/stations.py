"""Where the mobile base stands, and what it lays from each spot.

Version 10 gives the robot a wheeled base, so it can build a structure that
is bigger than one reach (a house): it builds everything it can reach from
one spot ("station"), then asks to be moved to the next one.

plan_stations() picks the stations and splits the bricks between them:

* a station is a spot on the slab where the base fits, clear of the planned
  structure. Version 11: it may be inside a closed shape too, as long as the
  robot can still drive out after laying from there (the pieces that would
  wall it in are left for later, laid from outside);
* from each station the robot lays every brick it can reach whose
  prerequisites are already laid: the bricks under it (it must rest on
  them) and, in its own course, the bricks that must go first so the open
  fingers never come down beside a brick already there (prerequisites());
* the next station is the one from which the most bricks can then be laid
  (nearest first if two are equal), reachable along a path that keeps the
  base clear of the bricks laid so far. Version 11: the path is found on a
  grid (GRID m), so it can go round corners and through gaps the walls still
  have; the ground where a wall is still to be laid is free to drive over;
* it stops when every brick is assigned; a brick no station can reach is
  reported.

Plain Python (no ROS), so it is tested on its own.
"""

import heapq
import math

import numpy as np

from brick_arm import layout as L

# m: the tracked base seen from above, round its axis. Version 13: with the
# brick tray at the back it reaches tray_radius() (0.56 m); it was 0.42.
BASE_RADIUS = max(0.42, round(L.tray_radius() + 0.01, 2))
# The work cell: the yellow and black safety barrier round the slab, at
# +-WORK_CELL m. The base (and its chassis) stays inside it, so it never drives
# into the barrier or the scenery beyond; the slides themselves reach +-4.5 m.
WORK_CELL = 4.4
BASE_LIMIT = 3.9       # m: the base axis stays within this (chassis inside the barrier)
EXCLUDE_RADIUS = 0.4    # m round a spot ruled out (no supply room): its neighbours too
CELL_NOTE = (f'the robot stays inside the safety barrier, its base within '
             f'+-{BASE_LIMIT:g} m of the start, and is never walled in')
INSIDE_WEIGHT = 0.6    # a spot inside the structure is chosen only if it lays far more
GRID = 0.125           # m: the ground grid paths are found on (version 11)
DRIVE_CLEAR = 0.06     # m: free ground kept between the driving base and laid bricks
STATION_STEP = 0.25    # m: stations are tried on this grid
MAX_STATIONS = 12
STRUCTURE_CLEAR = 0.12  # m: free ground kept between the base and the structure
START = (0.0, 0.0)     # where the robot stands when Gazebo starts


def slot_rect(s, grow=0.0):
    return L.rect_corners(s.x, s.y, s.yaw, s.length, L.BRICK_WIDTH, grow)


def prerequisites(slots):
    """For each slot (index), the indices of the slots that must be laid
    before it: the pieces of the course below that it rests on, and the
    pieces of its own course, earlier in the plan, whose open fingers would
    come down on it if it were laid first."""
    out = []
    body = [slot_rect(s) for s in slots]
    under = [slot_rect(s, -0.002) for s in slots]
    fingers = [L.finger_rects(s) for s in slots]
    by_course = {}
    for i, s in enumerate(slots):
        by_course.setdefault(s.course, []).append(i)
    for i, s in enumerate(slots):
        need = set()
        for k in by_course.get(s.course - 1, []):
            if L.rects_overlap(under[i], body[k]):
                need.add(k)
        for k in by_course.get(s.course, []):
            if k < i and any(L.rects_overlap(f, body[i]) for f in fingers[k]):
                need.add(k)
        out.append(need)
    return out


class Clearance:
    """Answers "does the base standing at (x, y) keep clear of these rects?"
    quickly: centres worked out once, answers cached to the centimetre."""

    def __init__(self, rects, radius=BASE_RADIUS + STRUCTURE_CLEAR):
        self.rects = [(sum(p[0] for p in r) / 4, sum(p[1] for p in r) / 4, list(r))
                      for r in rects]
        self.radius = radius
        self.cache = {}

    def __call__(self, x, y):
        key = (round(x, 2), round(y, 2))
        got = self.cache.get(key)
        if got is None:
            got = self.cache[key] = self._check(*key)
        return got

    def _check(self, x, y):
        reach = self.radius + 0.2
        for cx, cy, r in self.rects:
            if abs(x - cx) > reach or abs(y - cy) > reach:
                continue
            if _dist_to_rect(x, y, r) < self.radius:
                return False
        return True


def _base_clear(x, y, rects, radius=BASE_RADIUS + STRUCTURE_CLEAR):
    """True if the base standing at (x, y) keeps `radius` from every rect
    (rects: corner lists, or a Clearance)."""
    if isinstance(rects, Clearance):
        return rects(x, y)
    return Clearance(rects, radius)(x, y)


def _dist_to_rect(px, py, r):
    if L._inside(px, py, list(r)):
        return 0.0
    best = math.inf
    for a, b in zip(r, r[1:] + r[:1]):
        best = min(best, _dist_to_segment(px, py, a, b))
    return best


def _dist_to_segment(px, py, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    if dx == dy == 0:
        t = 0.0
    else:
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def path_clear(p, q, rects, step=0.05):
    """True if the base can drive in a straight line from p to q."""
    n = max(1, int(math.dist(p, q) / step))
    return all(_base_clear(p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n, rects)
               for k in range(n + 1))


def base_path(p, q, rects):
    """Waypoints (after p) to drive the base from p to q clear of `rects`
    (corner lists, or a Clearance): straight if it can, else the shortest
    way round on the ground grid (version 11), with as few turns as the
    grid allows. None if there is no way."""
    if path_clear(p, q, rects):
        return (tuple(q),)
    if isinstance(rects, Clearance):
        ground = Ground([r for _, _, r in rects.rects], rects.radius)
    else:
        ground = Ground(rects, BASE_RADIUS + STRUCTURE_CLEAR)
    return ground.path(p, q)


class Ground:
    """Where the base can stand and drive: a GRID m grid over the work cell
    (+-BASE_LIMIT), each point free if the base standing there keeps
    `radius` from every rect. Paths are the shortest over the grid (8
    neighbours), then straightened where the straight line is clear."""

    def __init__(self, rects=(), radius=BASE_RADIUS + DRIVE_CLEAR):
        self.radius = radius
        self.n = int(BASE_LIMIT / GRID + 1e-9)
        ks = np.arange(-self.n, self.n + 1) * GRID
        self.gx, self.gy = np.meshgrid(ks, ks, indexing='ij')
        self.blocked = np.zeros(self.gx.shape, bool)
        self.parts = []           # (cx, cy, ux, uy, half length, half width)
        for r in rects:
            self.add(r)

    def copy(self):
        g = Ground.__new__(Ground)
        g.radius, g.n, g.gx, g.gy = self.radius, self.n, self.gx, self.gy
        g.blocked = self.blocked.copy()
        g.parts = list(self.parts)
        return g

    def add(self, r):
        """Block the ground round rect r (4 corners in order)."""
        r = [tuple(map(float, p)) for p in r]
        cx, cy = sum(p[0] for p in r) / 4, sum(p[1] for p in r) / 4
        ex, ey = r[1][0] - r[0][0], r[1][1] - r[0][1]
        fx, fy = r[3][0] - r[0][0], r[3][1] - r[0][1]
        el, fl = math.hypot(ex, ey), math.hypot(fx, fy)
        if el < 1e-9 or fl < 1e-9:
            return
        part = (cx, cy, ex / el, ey / el, el / 2, fl / 2)
        self.parts.append(part)
        reach = self.radius + math.hypot(el, fl) / 2
        lo_i = max(0, int(math.floor((cx - reach) / GRID)) + self.n)
        hi_i = min(2 * self.n, int(math.ceil((cx + reach) / GRID)) + self.n)
        lo_j = max(0, int(math.floor((cy - reach) / GRID)) + self.n)
        hi_j = min(2 * self.n, int(math.ceil((cy + reach) / GRID)) + self.n)
        if lo_i > hi_i or lo_j > hi_j:
            return
        sx = self.gx[lo_i:hi_i + 1, lo_j:hi_j + 1]
        sy = self.gy[lo_i:hi_i + 1, lo_j:hi_j + 1]
        self.blocked[lo_i:hi_i + 1, lo_j:hi_j + 1] |= _part_dist(part, sx, sy) < self.radius

    def free_points(self, xs, ys):
        """For points (arrays): True where the base keeps clear of every rect."""
        xs, ys = np.asarray(xs, float), np.asarray(ys, float)
        ok = (np.abs(xs) <= BASE_LIMIT + 1e-6) & (np.abs(ys) <= BASE_LIMIT + 1e-6)
        for part in self.parts:
            ok &= _part_dist(part, xs, ys) >= self.radius
        return ok

    def segment_clear(self, a, b, step=0.04):
        k = max(1, int(math.dist(a, b) / step))
        t = np.linspace(0.0, 1.0, k + 1)
        return bool(self.free_points(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t).all())

    def cell(self, p):
        i = int(round(p[0] / GRID)) + self.n
        j = int(round(p[1] / GRID)) + self.n
        return min(max(i, 0), 2 * self.n), min(max(j, 0), 2 * self.n)

    def point(self, c):
        return (round((c[0] - self.n) * GRID, 4), round((c[1] - self.n) * GRID, 4))

    def spread(self, start):
        """Shortest grid distance (m) from `start` to every cell it can reach
        (dict cell -> (distance, previous cell)). The start cell counts as
        free even if it is not (the base is already there)."""
        size = 2 * self.n + 1
        blocked = self.blocked
        s = self.cell(start)
        best = {s: (0.0, None)}
        heap = [(0.0, s)]
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        while heap:
            d, c = heapq.heappop(heap)
            if d > best[c][0] + 1e-12:
                continue
            i, j = c
            for di, dj, w in steps:
                a, b = i + di, j + dj
                if not (0 <= a < size and 0 <= b < size) or blocked[a, b]:
                    continue
                if di and dj and (blocked[i + di, j] or blocked[i, j + dj]):
                    continue                      # no squeezing past a corner
                nd = d + w * GRID
                old = best.get((a, b))
                if old is None or nd < old[0] - 1e-12:
                    best[(a, b)] = (nd, c)
                    heapq.heappush(heap, (nd, (a, b)))
        return best

    def path(self, p, q, reach=None):
        """Waypoints after p to q (or None), from spread(p) if given."""
        reach = reach if reach is not None else self.spread(p)
        end = self.cell(q)
        if end not in reach or not bool(self.free_points([q[0]], [q[1]])[0]):
            return None
        cells, c = [], end
        while c is not None:
            cells.append(c)
            c = reach[c][1]
        pts = [tuple(p)] + [self.point(c) for c in reversed(cells[:-1])][1:] + [tuple(q)]
        if len(cells) == 1:
            pts = [tuple(p), tuple(q)]
        # Straighten: from each waypoint, go as far as a clear straight line goes.
        out, k = [], 0
        while k < len(pts) - 1:
            far = k + 1
            for m in range(len(pts) - 1, k + 1, -1):
                if self.segment_clear(pts[k], pts[m]):
                    far = m
                    break
            out.append(pts[far])
            k = far
        return tuple(tuple(p_) for p_ in out)

    def length(self, p, way):
        here, total = tuple(p), 0.0
        for q in way:
            total += math.dist(here, q)
            here = q
        return total


def _part_dist(part, xs, ys):
    """Distance from points to a rect given as (cx, cy, ux, uy, hl, hw)."""
    cx, cy, ux, uy, hl, hw = part
    dx, dy = xs - cx, ys - cy
    u = np.abs(dx * ux + dy * uy) - hl
    v = np.abs(-dx * uy + dy * ux) - hw
    return np.hypot(np.maximum(u, 0.0), np.maximum(v, 0.0))


def can_get_out(ground, here, bounds):
    """True if the base at `here` can drive to somewhere outside `bounds`
    (min x, min y, max x, max y of the structure, grown by the base's size):
    it is not walled in. Also True if there is no such ground at all."""
    x0, y0, x1, y1 = bounds
    outside = ((ground.gx < x0) | (ground.gx > x1) | (ground.gy < y0) | (ground.gy > y1)) \
        & ~ground.blocked
    if not outside.any():
        return True
    for c in ground.spread(here):
        if outside[c]:
            return True
    return False


def way_out(ground, here, bounds):
    """Waypoints from `here` to the nearest ground outside `bounds`, or None."""
    x0, y0, x1, y1 = bounds
    reach = ground.spread(here)
    best = None
    for c, (d, _) in reach.items():
        x, y = ground.point(c)
        if (x < x0 or x > x1 or y < y0 or y > y1) and (best is None or d < best[0]):
            best = (d, c)
    if best is None:
        return None
    return ground.path(here, ground.point(best[1]), reach)


def reaches(base, s, travel_z):
    """True if the arm standing at `base` can lay slot s: its corners keep
    WALL_MIN_RADIUS from the base axis and the laying and travel heights are
    within reach."""
    x, y = s.x - base[0], s.y - base[1]
    hw, hl = L.BRICK_WIDTH / 2, s.length / 2
    for du, dv in ((hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw)):
        cx, cy = L._rot(du, dv, s.yaw)
        if math.hypot(x + cx, y + cy) < L.WALL_MIN_RADIUS:
            return False
    return all(L._reachable(x, y, z, s.yaw) for z in (s.z + L.PLACE_CLEARANCE, travel_z))


def candidates(slots, poly=None):
    """Spots where the base fits: on the slab and clear of the structure.
    Version 11: inside a closed shape `poly` too (plan_stations makes sure
    the robot is never walled in); `poly` is kept for older callers."""
    rects = [slot_rect(s) for s in slots]
    xs = [p[0] for r in rects for p in r]
    ys = [p[1] for r in rects for p in r]
    clear = Clearance(rects)
    out = []
    k = int(BASE_LIMIT / STATION_STEP + 1e-9)
    for i in range(-k, k + 1):
        for j in range(-k, k + 1):
            x, y = round(i * STATION_STEP, 4), round(j * STATION_STEP, 4)
            # no point standing further than the arm reaches from everything
            if (x < min(xs) - 2.0 or x > max(xs) + 2.0 or y < min(ys) - 2.0
                    or y > max(ys) + 2.0):
                continue
            if clear(x, y):
                out.append((x, y))
    return out


def _buildable(reach, prereq, done, order):
    """Slots (indices, in build order) that can be laid from a station that
    reaches `reach`, with `done` already laid."""
    got, have = [], set(done)
    changed = True
    while changed:
        changed = False
        for i in order:
            if i not in have and i in reach and prereq[i] <= have:
                got.append(i)
                have.add(i)
                changed = True
    return got


def plan_stations(slots, travel_z, poly=None, start=START, exclude=(), done=()):
    """(stations [(x, y)], station index per slot, build order [slot
    indices], paths [waypoints from the previous station, or from `start`
    for the first]). `exclude`: spots not to stand on (no room for a supply
    there). `done`: slots already laid (version 11: planning again from
    where the robot was driven to; they get station -1 and are not in the
    build order). Raises layout.ReachError if part of the structure can't
    be reached from anywhere."""
    prereq = prerequisites(slots)
    order = list(range(len(slots)))
    done = set(done)
    spots = candidates(slots, poly)
    body = [slot_rect(s) for s in slots]
    rects = Clearance(body)
    if tuple(start) not in spots and rects(*start):
        spots.append(tuple(start))
    spots = [p for p in spots if not any(math.dist(p, q) < EXCLUDE_RADIUS for q in exclude)]
    reach = {}
    for p in spots:
        got = frozenset(i for i, s in enumerate(slots)
                        if math.hypot(s.x - p[0], s.y - p[1]) < 2.0 and reaches(p, s, travel_z))
        if got:
            reach[p] = got
    if not reach and len(done) < len(slots):
        raise L.ReachError('no spot on the slab lets the robot reach this structure')
    covered = set().union(*reach.values()) if reach else set()
    by_slot = {}
    for p, r in reach.items():
        for i in r:
            by_slot.setdefault(i, []).append(p)
    missing = [i for i in order if i not in covered and i not in done]
    if missing:
        s = slots[missing[0]]
        raise L.ReachError(f'course {s.course + 1}, piece {s.column + 1} at ({s.x:.2f}, '
                           f'{s.y:.2f}) can\'t be reached from anywhere the robot can stand '
                           f'({CELL_NOTE}); move the structure towards the middle of the '
                           f'slab or make it smaller')
    # The base drives round the bricks laid so far (not the ones still to come).
    ground = Ground([body[i] for i in done])
    grow = ground.radius + GRID
    xs = [p[0] for r in body for p in r]
    ys = [p[1] for r in body for p in r]
    bounds = (min(xs) - grow, min(ys) - grow, max(xs) + grow, max(ys) + grow)
    hull = L._hull([p for r in body for p in r]) if len(body) > 1 else None
    stations, station_of, build, paths = [], {i: -1 for i in done}, [], []
    here = tuple(start)
    while len(done) < len(slots):
        if len(stations) >= MAX_STATIONS:
            raise L.ReachError(f'this structure would need more than {MAX_STATIONS} '
                               f'robot positions; make it smaller')
        spread = ground.spread(here)
        options = []
        for p, r in reach.items():
            if not (r - done):
                continue
            if p != here and ground.cell(p) not in spread:
                continue
            got = _buildable(r, prereq, done, order)
            if got:
                dist = spread[ground.cell(p)][0] if p != here else 0.0
                # Where the robot already stands first, if it can lay anything
                # from there (it starts building without being moved); then
                # most bricks; then the nearest. A spot inside the structure
                # counts for less: there is little room there for its bricks.
                inside = hull is not None and L._inside(p[0], p[1], hull)
                count = len(got) * (INSIDE_WEIGHT if inside else 1.0)
                options.append(((p == here and not stations, count, -dist), p, r, got))
        options.sort(key=lambda o: o[0], reverse=True)
        best = fallback = None
        for _, p, r, got in options:
            path = ground.path(here, p, spread) if p != here else ()
            if path is None:
                continue
            got = _not_walled_in(ground, p, r, got, body, prereq, done, order, bounds)
            if not got:
                continue
            if fallback is None:
                fallback = (p, got, path)
            # Look one step ahead: every piece still to lay must still have
            # a spot the robot can drive to (else a room closed too early
            # leaves a wall that can only be laid from inside out of reach).
            if _rest_reachable(ground, p, got, body, by_slot, done):
                best = (p, got, path)
                break
        best = best or fallback
        if best is None:
            i = next(i for i in order if i not in done)
            s = slots[i]
            raise L.ReachError(f'the robot can\'t get to a place from which to lay course '
                               f'{s.course + 1}, piece {s.column + 1} ({CELL_NOTE}, and '
                               f'drives round the laid walls, never through them); move the '
                               f'structure or make it smaller')
        p, got, path = best
        k = len(stations)
        stations.append(p)
        paths.append(path)
        for i in got:
            station_of[i] = k
            ground.add(body[i])
        build += got
        done |= set(got)
        here = p
    return stations, [station_of[i] for i in range(len(slots))], build, paths


def _rest_reachable(ground, p, got, body, by_slot, done):
    """After laying `got` from p, can the robot still drive to a spot from
    which to lay each piece still to come?"""
    rest = [i for i in by_slot if i not in done and i not in got]
    if not rest:
        return True
    after = ground.copy()
    for i in got:
        after.add(body[i])
    spread = after.spread(p)
    return all(any(q == p or after.cell(q) in spread for q in by_slot[i]) for i in rest)


def _not_walled_in(ground, p, r, got, body, prereq, done, order, bounds):
    """The pieces of `got` (laid from p) that leave the robot a way out: if
    laying them all would wall it in, the pieces across its nearest way out
    are left for later (laid from outside), with everything resting on them."""
    after = ground.copy()
    for i in got:
        after.add(body[i])
    if can_get_out(after, p, bounds):
        return got
    out = way_out(ground, p, bounds)
    if out is None:
        return []
    pts = [p] + list(out)
    keep_off = set()
    for a, b in zip(pts, pts[1:]):
        for i in got:
            # a piece within the base's reach of the way out would block it
            if _segment_near_rect(a, b, body[i], ground.radius + GRID):
                keep_off.add(i)
    got = _buildable(frozenset(r) - keep_off, prereq, done, order)
    after = ground.copy()
    for i in got:
        after.add(body[i])
    return got if got and can_get_out(after, p, bounds) else []


def _segment_near_rect(a, b, rect, radius, step=0.04):
    k = max(1, int(math.dist(a, b) / step))
    for m in range(k + 1):
        x = a[0] + (b[0] - a[0]) * m / k
        y = a[1] + (b[1] - a[1]) * m / k
        if _dist_to_rect(x, y, list(rect)) < radius:
            return True
    return False


def corridor_rects(stations, paths, start=START):
    """Ground the base drives over or stands on (rects), kept clear of
    supply bricks and pallets."""
    out = []
    here = tuple(start)
    d = 2 * BASE_RADIUS
    for p, path in zip(stations, paths):
        out.append(L.rect_corners(p[0], p[1], 0.0, d, d))
        for q in path:
            mx, my = (here[0] + q[0]) / 2, (here[1] + q[1]) / 2
            length = math.dist(here, q)
            if length > 1e-6:
                out.append(L.rect_corners(mx, my, math.atan2(q[1] - here[1], q[0] - here[0]),
                                          length + d, d))
            here = q
        here = p
    return out


def side_name(here, there):
    """'to the right' etc.: which way the base goes from `here` to `there`,
    as seen from the start looking along +y (the site plan's 'up')."""
    dx, dy = there[0] - here[0], there[1] - here[1]
    if abs(dx) >= abs(dy):
        return 'to the right (+x)' if dx > 0 else 'to the left (-x)'
    return 'forward (+y)' if dy > 0 else 'back (-y)'
