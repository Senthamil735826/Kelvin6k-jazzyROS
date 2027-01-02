"""Is each laid brick where it should be? Plain Python (no ROS), used by
the wall_inspector node and the tests."""

import math

POSITION_TOL = 0.008            # m: further than this from the slot = misplaced
HEIGHT_TOL = 0.010              # m
TURN_TOL = math.radians(3.0)    # rad
MISSING_DIST = 0.06             # m: further than this = not in its slot at all
TIPPED_UP = math.cos(math.radians(10))  # brick's up axis below this = on its side
# The gripper hand (palm) above the fingers, as in the URDF: 0.06 m along the
# brick, 0.20 m across, from 0.05 to 0.12 m above the grip point.
PALM_ALONG, PALM_ACROSS = 0.06, 0.20
PALM_LOW, PALM_HIGH = 0.05, 0.12
PALM_MARGIN = 0.005


def slot_turn(yaw, slot):
    """How far a brick's heading is from its slot's (a square half brick
    looks the same turned 90 deg)."""
    from brick_arm import layout
    return layout.heading_gap(yaw, slot.yaw, layout.turn_period(slot.length))


def angle_diff(a, b):
    """Smallest difference between two brick headings (a brick looks the
    same turned 180 deg)."""
    return abs((a - b + math.pi / 2) % math.pi - math.pi / 2)


def classify(slot, pose):
    """'ok', 'misplaced', 'missing' or 'tipped' for a brick at `pose`
    (x, y, z, yaw, up) that belongs in `slot`; pose None = not seen."""
    if pose is None:
        return 'missing'
    x, y, z, yaw, up = pose
    if up < TIPPED_UP:
        return 'tipped'
    d = math.hypot(x - slot.x, y - slot.y)
    dz = abs(z - slot.z)
    if d > MISSING_DIST or dz > 0.03:
        return 'missing'
    if d > POSITION_TOL or dz > HEIGHT_TOL or slot_turn(yaw, slot) > TURN_TOL:
        return 'misplaced'
    return 'ok'


def inspect(lay, assignments, poses):
    """Report for the given assignments {slot index: brick} and poses
    {brick: (x, y, z, yaw, up)}. Plain Python, so it is unit-tested."""
    faults, ok = [], 0
    for index, n in sorted(assignments.items()):
        slot = lay.slots[index]
        pose = poses.get(n)
        kind = classify(slot, pose)
        if kind == 'ok':
            ok += 1
            continue
        fault = {'slot': index, 'brick': n, 'kind': kind, 'course': slot.course,
                 'offset_mm': None, 'turn_deg': None, 'pose': None}
        if pose is not None:
            fault['offset_mm'] = round(math.dist(pose[:3], (slot.x, slot.y, slot.z)) * 1000, 1)
            fault['turn_deg'] = round(math.degrees(slot_turn(pose[3], slot)), 1)
            fault['pose'] = [round(v, 4) for v in pose]
        faults.append(fault)
    return {'laid': len(assignments), 'ok': ok, 'faults': faults}


def _brick_corners(pose, length, grow=0.0):
    from brick_arm import layout
    x, y, _, yaw, _ = pose
    return layout.rect_corners(x, y, yaw, length, layout.BRICK_WIDTH, grow)


def pick_hazard(n, poses, lengths):
    """Why picking brick n at its real pose would be unsafe, or None.

    poses: {brick: (x, y, z, yaw, up)}; lengths: {brick: length}. Checks that
    it lies flat, that nothing rests on it, that the open fingers come
    down clear of every other brick at the same height, and that the
    gripper hand above the fingers clears any higher brick next to it (a
    brick in a lower layer of a pallet whose neighbour line is still full)."""
    from brick_arm import layout
    pose = poses.get(n)
    if pose is None:
        return f'brick {n} is not seen in Gazebo'
    x, y, z, yaw, up = pose
    if up < TIPPED_UP:
        return f'brick {n} has tipped over'
    body = _brick_corners(pose, lengths[n])
    fingers = layout.finger_rects(layout.Slot(x, y, z, yaw, 0, 0, lengths[n]))
    palm = layout.rect_corners(x, y, yaw, PALM_ALONG, PALM_ACROSS, PALM_MARGIN)
    half = layout.BRICK_HEIGHT / 2
    for m, other in poses.items():
        if m == n or m not in lengths:
            continue
        ob = _brick_corners(other, lengths[m])
        if other[2] > z + 0.03 and layout.rects_overlap(body, ob):
            return f'brick {m} is resting on brick {n}'
        if abs(other[2] - z) < 0.05 and any(layout.rects_overlap(f, ob) for f in fingers):
            return f'the open fingers would hit brick {m} next to brick {n}'
        if (other[2] + half > z + PALM_LOW and other[2] - half < z + PALM_HIGH
                and layout.rects_overlap(palm, ob)):
            return f'the gripper hand would hit brick {m}, higher up next to brick {n}'
    return None


def near_structure(pose, slots, margin=0.15):
    """True if a brick at `pose` lies on or within `margin` of any slot."""
    from brick_arm import layout
    x, y = pose[0], pose[1]
    return any(layout._distance_to_wall(x, y, s.x, s.y, s.yaw, s.length / 2,
                                        layout.BRICK_WIDTH / 2) < margin for s in slots)
