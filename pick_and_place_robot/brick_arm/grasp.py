"""How to pick up one brick, and where to put the gripper to lay it.

Plain Python (no ROS), so it is tested on its own.

Picking (plan_grasp): the brick's real pose comes from Gazebo. The gripper
closes across the brick's width, so it turns to the brick's heading; a
two-finger gripper is symmetric, so heading h and h + 180 deg are the same
grasp, and the wrist takes whichever is within +-90 deg (kinematics). It
comes straight down from the travel height to a hover point a few cm above
the brick, looks again (the brick may have been nudged), then goes down to
grip. A brick that is tipped, out of reach, or has no room for the open
fingers is not picked; the reason is returned.

Placing (held_offset, place_target): no grasp is perfect: the brick can sit
a little off-centre or turned in the fingers. Once it is locked and lifted,
its real pose is compared with the gripper's, and that offset is taken out
when it is laid, so the brick (not the gripper) lands on its slot.
"""

import math
from dataclasses import dataclass

from brick_arm import kinematics

HOVER = 0.06               # m above the grip point: stop and look again
TIPPED_UP = math.cos(math.radians(10))   # flatter than this: can't grip
TILT_WARN = math.cos(math.radians(3))
MAX_OFFSET = 0.03          # m: a bigger offset in the fingers means a bad grasp
MAX_TURN = math.radians(10)


def wrap_heading(a):
    """A brick heading in [-90, 90) deg: a brick looks the same turned 180."""
    return (a + math.pi / 2) % math.pi - math.pi / 2


@dataclass(frozen=True)
class Grasp:
    grip: tuple          # (x, y, z) grip point = brick centre
    hover: tuple         # straight above grip, HOVER higher
    above: tuple         # straight above grip at travel height
    yaw: float           # gripper heading (rad), wrapped to the brick's heading
    wrist: float         # wrist-roll angle this needs (rad)
    note: str            # one line for the log


def plan_grasp(pose, travel_z, planned_xy=None):
    """(Grasp, None) for a brick at `pose` = (x, y, z, yaw, up), or
    (None, reason) when it can't be picked safely."""
    x, y, z, yaw, up = pose
    if up < TIPPED_UP:
        return None, f'it is tipped over ({math.degrees(math.acos(max(-1.0, min(1.0, up)))):.0f} '\
                     f'deg from flat); the fingers can only grip a flat brick'
    heading = wrap_heading(yaw)
    grip, hover, above = (x, y, z), (x, y, z + HOVER), (x, y, travel_z)
    try:
        q = kinematics.inverse(*grip, yaw=heading)
        kinematics.inverse(*hover, yaw=heading)
        kinematics.inverse(*above, yaw=heading)
    except kinematics.UnreachableError as exc:
        return None, f'it is out of reach where it lies ({exc})'
    parts = [f'lies at ({x:.3f}, {y:.3f}) turned {math.degrees(heading):.1f} deg']
    if planned_xy is not None:
        off = math.hypot(x - planned_xy[0], y - planned_xy[1])
        if off > 0.005:
            parts.append(f'{off * 1000:.0f} mm from its supply spot')
    if up < TILT_WARN:
        parts.append(f'tilted {math.degrees(math.acos(min(1.0, up))):.1f} deg')
    action = (f'gripper turned to {math.degrees(heading):.1f} deg '
              f'(wrist {math.degrees(q[4]):.0f} deg), straight down from above')
    return Grasp(grip, hover, above, heading, q[4], ', '.join(parts) + ' -> ' + action), None


def moved(pose_a, pose_b, dist=0.005, turn=math.radians(2)):
    """True if a brick moved between two looks."""
    return (math.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1]) > dist
            or abs(wrap_heading(pose_a[3] - pose_b[3])) > turn)


def held_offset(brick_pose, gripper_xyz, gripper_yaw, period=2 * math.pi):
    """How a held brick sits in the gripper: (along, across, dz, turn) in
    the gripper's frame, or None if it is too far off to trust. period: the
    turn that looks the same (math.pi / 2 for a square half brick, whose
    heading Gazebo may name 90 deg from the gripper's)."""
    bx, by, bz, byaw, _ = brick_pose
    dx, dy = bx - gripper_xyz[0], by - gripper_xyz[1]
    c, s = math.cos(gripper_yaw), math.sin(gripper_yaw)
    along, across = c * dx + s * dy, -s * dx + c * dy
    turn = wrap_heading(byaw - gripper_yaw)
    if period < 2 * math.pi:
        turn = (turn + period / 2) % period - period / 2
    if math.hypot(along, across) > MAX_OFFSET or abs(turn) > MAX_TURN:
        return None
    return along, across, bz - gripper_xyz[2], turn


def place_target(x, y, z, yaw, offset):
    """Gripper (x, y, z, yaw) that puts a brick held with `offset` at
    (x, y, z) with heading `yaw`."""
    if offset is None:
        return x, y, z, yaw
    along, across, dz, turn = offset
    g = yaw - turn
    c, s = math.cos(g), math.sin(g)
    return x - (c * along - s * across), y - (s * along + c * across), z - dz, g
