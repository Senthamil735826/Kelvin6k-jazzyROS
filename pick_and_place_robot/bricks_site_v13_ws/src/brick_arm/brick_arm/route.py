"""Route planning: a quick, collision-free way through the build.

Plain Python (no ROS), so it is tested on its own. brick_place asks it three
things for every brick:

* which brick to fetch next (rank_bricks): of the waiting bricks that fit the
  slot and can be picked safely right now, the one the arm can fetch and lay
  soonest, counting the swing to it and the swing on to the slot;
* which way round to hold it (best_heading): a two-finger gripper grips a
  brick the same way at heading h and h + 180 deg, so the wrist takes
  whichever it reaches sooner;
* how high to swing (travel_height): the lowest height at which the gripper,
  and the brick it carries, clear every brick, pallet and laid course along
  the real joint-space path of the swing (checked point by point with the
  forward kinematics), never above the layout's fixed travel height.

estimate() runs the whole build on paper with the same timing rules as
brick_place, so the saving can be measured before Gazebo runs.

The times here must match brick_place: it imports its timing constants from
this module.
"""

import math
from dataclasses import dataclass, replace

from brick_arm import kinematics, layout, tracks

# Speeds, in real units. Version 10: the real robot's joints turn at 1.5
# rpm and the gripper moves in straight lines at 200 mm/s (the mobile base
# too): REAL_*, still the default. Version 10.3 lets the arm go faster, up to
# MAX_* (8 rpm stays under 90% of the joint motors' 1.0 rad/s = 9.5 rpm; a
# straight move is also kept under every joint's limit). The base stays at
# 200 mm/s at most (its slides and wheels are near their limits). Every move
# speeds up smoothly, runs at its top speed, and slows down smoothly
# (profile()), so the top speed is never passed.
REAL_JOINT_RPM = 1.5
REAL_LINEAR_MM_S = 200.0
REAL_BASE_MM_S = 200.0
MAX_JOINT_RPM = 8.0
MAX_LINEAR_MM_S = 800.0
MAX_BASE_MM_S = 500.0      # version 11: the base drives faster too (was 200)
MIN_JOINT_RPM = 0.1
MIN_LINEAR_MM_S = 10.0
RAMP = 0.25            # share of a move spent speeding up (and again slowing down)
PROFILE_PEAK = 1 / (1 - RAMP)   # top speed / average speed of a move
GRIPPER_TIME = 0.4     # s, open or close the fingers (they slide at 0.1 m/s)
SWING_FLOOR = 0.4      # s: no swing is shorter than this
LINEAR_FLOOR = 0.25    # s: nor a straight move (picking up, lifting away)
PLACE_FLOOR = 0.35     # s: lowering a brick into its slot stays this careful
GRIPPER_FLOOR = 0.4    # s: fingers open or close
LIMIT_MARGIN = 0.9     # never plan faster than 90% of a motor's limit


@dataclass(frozen=True)
class Speed:
    """The robot's speed settings, in the units a robot data sheet uses."""
    joint_rpm: float = REAL_JOINT_RPM       # every arm joint, revolutions per minute
    linear_mm_s: float = REAL_LINEAR_MM_S   # gripper in a straight line, mm/s
    base_mm_s: float = REAL_BASE_MM_S       # mobile base, mm/s

    @property
    def joint(self):
        """rad/s"""
        return self.joint_rpm * 2 * math.pi / 60

    @property
    def linear(self):
        """m/s"""
        return self.linear_mm_s / 1000

    @property
    def base(self):
        return self.base_mm_s / 1000

    def problem(self):
        """Why these speeds are not allowed, or None."""
        if not MIN_JOINT_RPM <= self.joint_rpm <= MAX_JOINT_RPM + 1e-9:
            return (f'joint speed must be {MIN_JOINT_RPM:g}-{MAX_JOINT_RPM:g} rpm '
                    f'(got {self.joint_rpm:g})')
        for name, v, top in (('linear', self.linear_mm_s, MAX_LINEAR_MM_S),
                             ('base', self.base_mm_s, MAX_BASE_MM_S)):
            if not MIN_LINEAR_MM_S <= v <= top + 1e-9:
                return (f'{name} speed must be {MIN_LINEAR_MM_S:g}-{top:g} mm/s '
                        f'(got {v:g})')
        return None


DEFAULT = Speed()          # the real robot's speeds
# Version 10.3: speed choices in the window (name -> Speed).
PRESETS = {
    'real': Speed(REAL_JOINT_RPM, REAL_LINEAR_MM_S, REAL_BASE_MM_S),
    'fast': Speed(4.5, 500.0, 400.0),
    'fastest': Speed(MAX_JOINT_RPM, MAX_LINEAR_MM_S, MAX_BASE_MM_S),
}


def preset_of(speed):
    """The PRESETS name of these speeds, or None for own speeds."""
    return next((k for k, v in PRESETS.items() if v == speed), None)


def profile(tau):
    """(position, velocity) share at tau in [0, 1] of a smooth trapezoid move:
    the speed rises along a half cosine for the first RAMP of the time, stays
    at PROFILE_PEAK x the average, and falls the same way at the end."""
    tau = min(1.0, max(0.0, tau))
    vp, r = PROFILE_PEAK, RAMP
    if tau > 1 - r:
        s, v = profile(1 - tau)
        return 1 - s, v
    if tau < r:
        s = vp * (tau / 2 - r / (2 * math.pi) * math.sin(math.pi * tau / r))
        v = vp * (1 - math.cos(math.pi * tau / r)) / 2
        return s, v
    return vp * (r / 2 + tau - r), vp


# Clearance.
SWEEP = REACH_DOWN = 0.0


def _refresh():
    """Sizes that follow the brick in use (layout.set_brick calls this)."""
    global SWEEP, REACH_DOWN
    # m: anything closer than this to the grip point (sideways) is under the
    # gripper or the brick it holds (half the brick's diagonal + 3 cm).
    SWEEP = math.hypot(layout.BRICK_LENGTH, layout.BRICK_WIDTH) / 2 + 0.03
    # m: lowest point of the gripper or held brick below the grip point.
    REACH_DOWN = layout.BRICK_HEIGHT / 2 + 0.012


_refresh()
layout._BRICK_HOOKS.append(_refresh)
CLEARANCE = 0.04       # m: free space kept above anything the arm passes over
HEIGHT_STEP = 0.02     # m: travel heights tried, from low to high
PATH_SAMPLES = 24      # points checked along each swing
HOVER_ROOM = 0.02      # m: a swing ends at least this far above the hover point


def release_height(slot_z, carry_z):
    """Height to lift to after letting go of a brick laid at slot_z: the
    carry height, or higher if the fingers would not yet clear that brick."""
    return max(carry_z, slot_z + layout.BRICK_HEIGHT / 2 + CLEARANCE + REACH_DOWN + 0.005)


def carry_height(pick, heading, slot_xy, low, high, obstacles):
    """Lowest height (HEIGHT_STEP apart, from `low`) to lift a brick at pick
    = (x, y) to and swing it, held at this height, to above slot_xy without
    passing within CLEARANCE of anything; `high` if nothing lower works. The
    wrist turn does not move the grip point, so the slot heading doesn't
    matter here."""
    h = low
    while h < high - 1e-9:
        try:
            qa = kinematics.inverse_heading(pick[0], pick[1], h, heading)
            qb = kinematics.inverse_heading(slot_xy[0], slot_xy[1], h, heading)
        except kinematics.UnreachableError:
            h += HEIGHT_STEP
            continue
        if collision(path_points(qa, qb), obstacles) is None:
            return h
        h += HEIGHT_STEP
    return high


def joint_speed(name, speed):
    """Top speed planned for one joint (rad/s)."""
    return min(speed.joint, LIMIT_MARGIN * kinematics.JOINT_VELOCITY_LIMITS[name])


def scaled(seconds, speed, floor):
    """A short wait (letting a brick settle, a lock take hold): `floor` s.
    Waits don't depend on the arm's speed."""
    return floor


def swing_time(q_from, q_to, speed):
    """Seconds for a joint-space move (as brick_place times it): the joint
    that turns furthest runs at the top speed."""
    need = max(PROFILE_PEAK * abs(b - a) / joint_speed(name, speed)
               for name, a, b in zip(kinematics.JOINT_NAMES, q_from, q_to))
    return max(SWING_FLOOR, need)


def linear_time(p_from, p_to, speed, floor=LINEAR_FLOOR, yaw=None):
    """Seconds for a straight move (as brick_place times it): the gripper at
    most at the linear speed and, when the heading `yaw` is given, no joint
    past its top speed on the way."""
    t = max(floor, PROFILE_PEAK * math.dist(p_from, p_to) / speed.linear)
    if yaw is not None:
        try:
            qs = [kinematics.inverse_heading(*[a + (b - a) * k / 8 for a, b in zip(p_from, p_to)],
                                             yaw) for k in range(9)]
        except kinematics.UnreachableError:
            return t
        for j, name in enumerate(kinematics.JOINT_NAMES):
            travel = sum(abs(qs[k + 1][j] - qs[k][j]) for k in range(8))
            t = max(t, PROFILE_PEAK * travel / joint_speed(name, speed))
    return t


# ------------------------------------------------------------- headings

def heading_choices(brick_heading):
    """The two physical gripper headings that grip a brick lying at this heading."""
    h = math.atan2(math.sin(brick_heading), math.cos(brick_heading))
    other = h + math.pi if h < 0 else h - math.pi
    return (h, other)


def best_heading(x, y, z, brick_heading, q_now, speed, also=()):
    """(heading, q) of the gripper at (x, y, z) that grips a brick lying at
    brick_heading and that the arm reaches soonest from q_now. `also` are more
    (x, y, z) points the same heading must reach (e.g. the hover point).
    Raises kinematics.UnreachableError if neither heading works."""
    best = None
    for h in heading_choices(brick_heading):
        try:
            q = kinematics.inverse_heading(x, y, z, h)
            for p in also:
                kinematics.inverse_heading(*p, h)
        except kinematics.UnreachableError:
            continue
        t = swing_time(q_now, q, speed) if q_now is not None else abs(q[4])
        if best is None or t < best[0] - 1e-9:
            best = (t, h, q)
    if best is None:
        raise kinematics.UnreachableError(f'({x:.3f}, {y:.3f}, {z:.3f}) is out of reach')
    return best[1], best[2]


# ------------------------------------------------------------- obstacles

@dataclass(frozen=True)
class Obstacle:
    corners: tuple       # footprint on the ground
    top: float           # height of its top (m)
    what: str


def brick_obstacles(poses, lengths, skip=()):
    """Every brick Gazebo reports (supply bricks and laid bricks alike), at
    its real pose; poses: {n: (x, y, z, yaw, up)}."""
    out = []
    for n, (x, y, z, yaw, up) in poses.items():
        if n in skip or n not in lengths:
            continue
        # A brick that is not flat may stick up further: count its full length.
        top = z + (layout.BRICK_HEIGHT / 2 if up > 0.9 else lengths[n] / 2)
        out.append(Obstacle(tuple(layout.rect_corners(x, y, yaw, lengths[n],
                                                      layout.BRICK_WIDTH)), top, f'brick {n}'))
    return out


def pallet_obstacles(lay):
    """The pallets with the stock on them (the bricks in use are counted as
    bricks), and the stock part of a heap, brick by brick."""
    out = []
    on_pallet = set()
    for i, p in enumerate(lay.pallets, start=1):
        top = max([z + layout.BRICK_HEIGHT / 2 for _, _, z in p.stock] + [layout.PALLET_HEIGHT])
        out.append(Obstacle(tuple(p.corners()), top, f'pallet {i}'))
        on_pallet.update((round(x, 4), round(y, 4), round(z, 4)) for x, y, z in p.stock)
    for k, (x, y, z, yaw, length) in enumerate(lay.stock, start=1):
        if (round(x, 4), round(y, 4), round(z, 4)) in on_pallet:
            continue
        out.append(Obstacle(tuple(layout.rect_corners(x, y, yaw, length, layout.BRICK_WIDTH)),
                            z + layout.BRICK_HEIGHT / 2, f'stock brick {k}'))
    return out


def _point_in(px, py, corners):
    sign = 0
    for i in range(len(corners)):
        ax, ay = corners[i]
        bx, by = corners[(i + 1) % len(corners)]
        c = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
        if c:
            if sign and (c > 0) != (sign > 0):
                return False
            sign = c
    return True


def _distance(px, py, corners):
    """Distance from a point to a convex footprint (0 inside it)."""
    if _point_in(px, py, corners):
        return 0.0
    best = float('inf')
    for i in range(len(corners)):
        ax, ay = corners[i]
        bx, by = corners[(i + 1) % len(corners)]
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(px - ax - t * dx, py - ay - t * dy))
    return best


def path_points(q_from, q_to, samples=PATH_SAMPLES):
    """Grip-point positions along a joint-space move (brick_place interpolates
    every joint at the same rate, so the path is the same whatever the timing)."""
    out = []
    for i in range(samples + 1):
        s = i / samples
        q = [a + (b - a) * s for a, b in zip(q_from, q_to)]
        out.append(kinematics.forward(q)[0])
    return out


def collision(points, obstacles, ignore_ends=()):
    """(point, obstacle) where the gripper (or the brick it holds) would come
    within CLEARANCE of an obstacle's top, or None. ignore_ends: obstacles
    that only count away from the first and last point (the brick being
    picked, the slot being filled: the arm moves straight up/down there)."""
    for i, (px, py, pz) in enumerate(points):
        end = i in (0, len(points) - 1)
        for ob in obstacles:
            if end and ob in ignore_ends:
                continue
            if pz - REACH_DOWN < ob.top + CLEARANCE and _distance(px, py, ob.corners) < SWEEP:
                return (px, py, pz), ob
    return None


def travel_height(q_from, to_xy, to_heading, low, high, obstacles, ignore_ends=()):
    """(height, q at the end) for a swing from q_from to straight above
    to_xy at the lowest height in [low, high] (HEIGHT_STEP apart) at which the
    whole swing is clear. Falls back to `high` (the layout's fixed travel
    height, which clears everything by construction) if nothing lower is."""
    h = low
    while h < high - 1e-9:
        try:
            q = kinematics.inverse_heading(to_xy[0], to_xy[1], h, to_heading)
        except kinematics.UnreachableError:
            h += HEIGHT_STEP
            continue
        if collision(path_points(q_from, q), obstacles, ignore_ends) is None:
            return h, q
        h += HEIGHT_STEP
    return high, kinematics.inverse_heading(to_xy[0], to_xy[1], high, to_heading)


# ------------------------------------------------------------- choosing bricks

def rank_bricks(candidates, poses, slot_target, q_now, speed):
    """Order candidate bricks by how soon the arm can fetch one and swing on
    to its slot. candidates: brick numbers; poses: {n: (x, y, z, yaw, up)};
    slot_target: (x, y, z, yaw) of the slot. Unreachable bricks go last."""
    scored = []
    sx, sy, sz, syaw = slot_target
    for n in candidates:
        x, y, z, yaw, _ = poses[n]
        try:
            h, q_pick = best_heading(x, y, z + layout.LIFT / 2, yaw, q_now, speed)
            q_slot = kinematics.inverse_heading(sx, sy, sz + layout.LIFT / 2, syaw)
            alt = kinematics.inverse(sx, sy, sz + layout.LIFT / 2, yaw=syaw)
            t = (swing_time(q_now, q_pick, speed) if q_now is not None else 0.0) + min(
                swing_time(q_pick, q_slot, speed), swing_time(q_pick, alt, speed))
        except kinematics.UnreachableError:
            t = float('inf')
        scored.append((t, n))
    scored.sort()
    return [n for _, n in scored]


# ------------------------------------------------------------- whole build on paper

BASE_SETTLE = 3.0      # s: brick_place waits this long after the base stops


# The tracked base (version 12, tracks.py): a differential track drive. It
# turns on the spot (the tracks run opposite ways) and drives only forwards
# or backwards along its heading, like a real tracked machine; it never
# slides sideways. Before it builds it turns square to the site (heading 0):
# the arm stands on the chassis, so its angles are measured from it.
BASE_TURN_MAX = 0.9       # rad/s: the chassis's top turning speed (joint limit 1.0)
BASE_JOINTS = ('base_x', 'base_y', 'chassis_yaw') + tracks.JOINTS


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def square_turn(heading, to=0.0):
    """The turn (rad, -pi..pi) that brings `heading` round to `to`."""
    return _wrap(to - heading)


def drive_plan(path, start, heading=0.0, speed=DEFAULT, end_heading=None):
    """How the chassis drives along `path` (waypoints after `start`) from
    `heading` (rad): for every leg it turns on the spot to face along it -
    forwards, or backwards if that needs less turning - then drives straight,
    each with a smooth start and stop; with end_heading (v12) it turns on
    the spot at the end to face that way. Returns ([phase], final heading);
    a phase is ('turn', (x, y), from heading, to heading, seconds) or
    ('drive', (x, y), (x, y), heading, +1 forwards / -1 backwards, seconds)."""
    turn_rate = tracks.turn_rate(speed.base, BASE_TURN_MAX)
    phases, here, h = [], tuple(start), heading
    for q in path:
        q = tuple(q)
        d = math.dist(here, q)
        if d < 1e-6:
            continue
        along = math.atan2(q[1] - here[1], q[0] - here[0])
        forward = _wrap(along - h)
        backward = _wrap(along + math.pi - h)
        turn, sign = (forward, 1) if abs(forward) <= abs(backward) + 1e-9 else (backward, -1)
        if abs(turn) > 1e-3:
            phases.append(('turn', here, h, h + turn,
                           max(0.5, abs(turn) / turn_rate * PROFILE_PEAK)))
            h += turn
        phases.append(('drive', here, q, h, sign, max(0.5, d / speed.base * PROFILE_PEAK)))
        here = q
    if end_heading is not None:
        turn = square_turn(h, end_heading)
        if abs(turn) > 1e-4:
            phases.append(('turn', here, h, h + turn,
                           max(0.5, abs(turn) / turn_rate * PROFILE_PEAK)))
            h += turn
    return phases, h


def base_time(path, start, speed=DEFAULT, heading=0.0, end_heading=None):
    """Seconds to drive the base along `path` (waypoints after `start`),
    turning on the spot at every corner (drive_plan)."""
    return sum(p[-1] for p in drive_plan(path, start, heading, speed, end_heading)[0])


def drive_samples(path, start, heading=0.0, travel=(0.0, 0.0), speed=DEFAULT, steps=20,
                  end_heading=None):
    """Joint samples (t, positions, velocities) for BASE_JOINTS to drive
    along `path`: the slides, the chassis heading and the tracks' wheels,
    which turn exactly as far as each belt runs (tracks.py: the belts run
    the same way when it drives, opposite ways when it turns). travel = how
    far the (left, right) belts have run so far (m). Also returns the final
    heading."""
    phases, final = drive_plan(path, start, heading, speed, end_heading)
    out, t0 = [], 0.0
    tl, tr = travel
    x, y, h = start[0], start[1], heading
    for phase in phases:
        duration = phase[-1]
        if phase[0] == 'turn':
            _, (x, y), h0, h1, _ = phase
            for i in range(0 if not out else 1, steps + 1):
                tau = i / steps
                s_, ds = profile(tau)
                arc = (h1 - h0) * s_ * tracks.GAUGE / 2       # each belt's run
                rate = (h1 - h0) * ds / duration
                belt = rate * tracks.GAUGE / 2
                out.append((t0 + tau * duration,
                            [x, y, h0 + (h1 - h0) * s_] + tracks.angles((tl - arc, tr + arc)),
                            [0.0, 0.0, rate] + tracks.rates((-belt, belt))))
            arc = (h1 - h0) * tracks.GAUGE / 2
            tl, tr, h = tl - arc, tr + arc, h1
        else:
            _, a, b, h, sign, _ = phase
            d = math.dist(a, b)
            for i in range(0 if not out else 1, steps + 1):
                tau = i / steps
                s_, ds = profile(tau)
                run = sign * d * s_
                belt = sign * d * ds / duration
                out.append((t0 + tau * duration,
                            [a[0] + (b[0] - a[0]) * s_, a[1] + (b[1] - a[1]) * s_, h]
                            + tracks.angles((tl + run, tr + run)),
                            [(b[0] - a[0]) * ds / duration, (b[1] - a[1]) * ds / duration, 0.0]
                            + tracks.rates((belt, belt))))
            tl, tr = tl + sign * d, tr + sign * d
            x, y = b
        t0 += duration
    return out, final


def estimate(lay, speed=DEFAULT, optimise=True):
    """Seconds of motion to build `lay` from the home pose, laying every
    slot once with no faults, as brick_place would move. optimise=False is
    the plain route: bricks in number order, the wrist's default turn, every
    swing at the layout's fixed travel height. A layout built from more than
    one robot position adds the drives between them (moved straight away,
    not counting how long a person takes to answer the move request)."""
    if lay.supply_style == 'tray':
        return _tray_estimate(lay, speed, optimise)
    if len(lay.stations) > 1:
        total, here, heading = 0.0, (0.0, 0.0), 0.0
        for k, p in enumerate(lay.stations):
            if k:
                phases, heading = drive_plan(lay.station_paths[k], here, heading, speed,
                                             end_heading=0.0)
                total += sum(ph[-1] for ph in phases) + BASE_SETTLE
            here = p
            part = lay.shifted(*p)
            slots = [i for i in range(lay.count) if lay.station_of_slot(i) == k]
            bricks = [n for n in range(1, lay.supply_count + 1) if lay.station_of_supply(n) == k]
            total += _estimate(part, speed, optimise, slots, bricks)
        return total
    return _estimate(lay, speed, optimise, range(lay.count), range(1, lay.supply_count + 1))


def _tray_estimate(lay, speed, optimise):
    """Version 13 (bricks on the robot's tray): station by station, the
    pieces in loads of one tray each, every load picked from the tray at
    that station. Not counted: the time a person takes to load the tray."""
    total, here, heading = 0.0, (0.0, 0.0), 0.0
    cap = layout.tray_capacity()
    cells = layout.tray_cells()
    for k, p in enumerate(lay.stations):
        if k:
            phases, heading = drive_plan(lay.station_paths[k], here, heading, speed,
                                         end_heading=0.0)
            total += sum(ph[-1] for ph in phases) + BASE_SETTLE
        here = p
        part = lay.shifted(*p)
        mine = [i for i in range(lay.count) if lay.station_of_slot(i) == k]
        for j in range(0, len(mine), cap):
            chunk = mine[j:j + cap]
            bricks = [i + 1 for i in chunk]
            spots = layout.tray_spots(bricks)
            supply, zs, yaws = list(part.supply), list(part.supply_z), list(part.supply_yaw)
            for n, c in spots.items():
                dx, dy, z = cells[c]
                supply[n - 1], zs[n - 1], yaws[n - 1] = (dx, dy), z, layout.TRAY_YAW
            loaded = replace(part, supply=tuple(supply), supply_z=tuple(zs),
                             supply_yaw=tuple(yaws), pallets=())
            total += _estimate(loaded, speed, optimise, chunk, bricks)
    return total


def _estimate(lay, speed, optimise, slot_indices, bricks):
    from brick_arm.inspection import pick_hazard
    poses = {n: (*lay.supply_pose(n), 1.0) for n in bricks}
    lengths = {n: lay.piece_length(n) for n in poses}
    walls = pallet_obstacles(lay)
    q = kinematics.inverse(*layout.HOME)
    total = 0.0
    waiting = list(poses)
    gripper_open = False
    t_grip = scaled(GRIPPER_TIME, speed, GRIPPER_FLOOR)
    for index in slot_indices:
        slot = lay.slots[index]
        fits = [n for n in waiting if abs(lengths[n] - slot.length) < 1e-6]
        if optimise:
            safe = [n for n in fits if pick_hazard(n, poses, lengths) is None]
            # (none safe: an estimate only, take one that fits anyway)
            n = rank_bricks(safe or fits, poses, (slot.x, slot.y, slot.z, slot.yaw), q,
                            speed)[0]
        else:
            n = fits[0]
        waiting.remove(n)
        x, y, z, yaw, _ = poses[n]
        hover = z + layout.PICK_HOVER
        obstacles = brick_obstacles(poses, lengths) + walls
        if optimise:
            heading, _ = best_heading(x, y, hover, yaw, q, speed, also=((x, y, z),))
            target = next(o for o in obstacles if o.what == f'brick {n}')
            h, q_above = travel_height(q, (x, y), heading, hover + HOVER_ROOM, lay.travel_z,
                                       obstacles, (target,))
        else:
            heading, h = yaw, lay.travel_z
            q_above = kinematics.inverse(x, y, h, yaw=heading)
        total += swing_time(q, q_above, speed)
        if not gripper_open:
            total += t_grip
            gripper_open = True
        total += linear_time((x, y, h), (x, y, z), speed, yaw=heading)        # straight down
        total += t_grip + scaled(0.3, speed, 0.1) + scaled(0.3, speed, 0.1)   # close, lock
        gripper_open = False
        # Carry it: everything else is an obstacle, the brick goes with the arm.
        del poses[n]
        obstacles = brick_obstacles(poses, lengths) + walls
        gz = slot.z + layout.PLACE_CLEARANCE
        if optimise:
            # Lift only as high as the swing to the slot needs.
            h2 = carry_height((x, y), heading, (slot.x, slot.y),
                              max(hover + HOVER_ROOM, gz + HOVER_ROOM), lay.travel_z, obstacles)
            q_lift = kinematics.inverse_heading(x, y, h2, heading)
            g, q_place = best_heading(slot.x, slot.y, h2, slot.yaw, q_lift, speed,
                                      also=((slot.x, slot.y, gz),))
            up = release_height(slot.z, h2)
        else:
            h2 = up = lay.travel_z
            q_lift = q_above
            q_place = kinematics.inverse(slot.x, slot.y, h2, yaw=slot.yaw)
        total += linear_time((x, y, z), (x, y, h2), speed, yaw=heading) + scaled(0.3, speed, 0.1)
        total += swing_time(q_lift, q_place, speed)
        g_place = kinematics.gripper_heading(q_place)
        total += linear_time((slot.x, slot.y, h2), (slot.x, slot.y, gz), speed, PLACE_FLOOR,
                             yaw=g_place)
        total += linear_time((slot.x, slot.y, gz), (slot.x, slot.y, up), speed, yaw=g_place)
        total += scaled(0.3, speed, 0.1) + t_grip + scaled(0.5, speed, 0.1)
        gripper_open = True
        q = (kinematics.inverse_heading(slot.x, slot.y, up, kinematics.gripper_heading(q_place))
             if optimise else q_place)
        poses[n] = (slot.x, slot.y, slot.z, slot.yaw, 1.0)
    total += swing_time(q, kinematics.inverse(*layout.HOME), speed)
    return total
