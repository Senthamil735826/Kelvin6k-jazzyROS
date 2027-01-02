"""Forward and inverse kinematics for the 5-axis brick-laying arm.

Joint order: base_yaw, shoulder, elbow, wrist_pitch, wrist_roll.

Zero pose: the arm points straight up. Shoulder, elbow and wrist pitch all
turn about their local +y axis, so a positive angle tilts the next link
forward (towards the direction the base is facing).

The inverse kinematics always returns the "elbow up" solution with the
gripper pointing straight down, which is all a pick-and-place task needs.
Plain Python only (no numpy) so it can be tested without ROS.
"""

import math

# Geometry (metres). Must match urdf/brick_arm.urdf.
BASE_HEIGHT = 0.46        # ground to base-yaw joint (a 46 cm pedestal)
SHOULDER_HEIGHT = 0.70    # ground to shoulder axis
UPPER_ARM = 1.00          # shoulder axis to elbow axis
FOREARM = 1.00            # elbow axis to wrist-pitch axis
WRIST_TO_GRIP = 0.25      # wrist-pitch axis to grip point

JOINT_NAMES = ['base_yaw', 'shoulder', 'elbow', 'wrist_pitch', 'wrist_roll']

# (lower, upper) in radians. Must match the URDF.
JOINT_LIMITS = {
    'base_yaw': (-math.pi, math.pi),
    'shoulder': (-1.6, 1.6),
    'elbow': (-2.8, 2.8),        # 160 deg each way, so the long arm folds in close
    'wrist_pitch': (-2.6, 2.6),
    'wrist_roll': (-math.pi, math.pi),
}

# Motor speed limits in rad/s. Must match the velocity="..." in the URDF.
# Version 10 works the joints at 1.5 rpm (0.157 rad/s, route.MAX_JOINT_RPM):
# the planner never asks for more (route.joint_speed). The motors themselves
# may go faster (1.0 rad/s): a joint that has sagged against its end stop
# while Gazebo starts needs that margin to get back on its path (with the
# limit at 1.67 rpm the elbow never left its stop in a test run).
JOINT_VELOCITY_LIMITS = {
    'base_yaw': 1.0,
    'shoulder': 1.0,
    'elbow': 1.0,
    'wrist_pitch': 1.0,
    'wrist_roll': 1.0,
}


class UnreachableError(ValueError):
    """The requested pose is out of reach or outside the joint limits."""


def _wrap_half_pi(angle):
    """Wrap to [-pi/2, pi/2). The two-finger gripper is symmetric, so a
    roll of a and a + pi grip the brick the same way."""
    return (angle + math.pi / 2) % math.pi - math.pi / 2


def inverse(x, y, z, yaw=0.0, check_limits=True):
    """Joint angles that put the grip point at (x, y, z), gripper pointing
    down, fingers closing across a brick whose long axis has heading `yaw`.

    Returns a tuple of five angles in JOINT_NAMES order.
    """
    r = math.hypot(x, y)
    if r < 0.05:
        raise UnreachableError('target is too close to the base axis')

    q1 = math.atan2(y, x)

    # Wrist-pitch axis sits straight above the grip point.
    wr = r
    wh = z + WRIST_TO_GRIP - SHOULDER_HEIGHT

    d = (wr * wr + wh * wh - UPPER_ARM ** 2 - FOREARM ** 2) / (2 * UPPER_ARM * FOREARM)
    if d > 1.0 or d < -1.0:
        raise UnreachableError(f'({x:.3f}, {y:.3f}, {z:.3f}) is out of reach')

    q3 = math.acos(d)  # positive = elbow up
    q2 = math.atan2(wr, wh) - math.atan2(FOREARM * math.sin(q3),
                                         UPPER_ARM + FOREARM * math.cos(q3))
    # Gripper direction from vertical is q2 + q3 + q4; pointing down is pi.
    q4 = math.pi - q2 - q3
    q4 = math.atan2(math.sin(q4), math.cos(q4))
    # With the gripper pointing down the finger axis heads q1 - q5 + pi/2.
    # We want it across the brick, i.e. yaw + pi/2.
    q5 = _wrap_half_pi(q1 - yaw)

    q = (q1, q2, q3, q4, q5)
    if check_limits:
        for name, value in zip(JOINT_NAMES, q):
            lo, hi = JOINT_LIMITS[name]
            if not lo <= value <= hi:
                raise UnreachableError(
                    f'{name}={value:.3f} rad is outside [{lo:.3f}, {hi:.3f}]')
    return q


def inverse_heading(x, y, z, heading):
    """Like inverse(), but the gripper ends up with exactly this physical
    heading (rad) instead of either of the two that grip a brick the same
    way. heading and heading + pi grip the same brick with the wrist turned
    half a turn apart: the route planner picks the one the wrist reaches
    sooner, and must then know which one it used (the way a brick sits in
    the fingers is measured in the gripper's own frame)."""
    q = inverse(x, y, z, yaw=heading)
    q5 = (q[0] - heading + math.pi) % (2 * math.pi) - math.pi
    lo, hi = JOINT_LIMITS['wrist_roll']
    if not lo <= q5 <= hi:
        raise UnreachableError(f'wrist_roll={q5:.3f} rad is outside [{lo:.3f}, {hi:.3f}]')
    return q[:4] + (q5,)


def gripper_heading(q):
    """Physical heading (rad) of the gripper for joint angles q: the
    inverse of inverse_heading()."""
    return math.atan2(math.sin(q[0] - q[4]), math.cos(q[0] - q[4]))


# ---------------------------------------------------------------- forward

def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _apply(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def forward(q):
    """Grip-point position and hand orientation for joint angles q.

    Follows the URDF joint chain exactly. Returns (position, rotation) where
    rotation is a 3x3 list whose columns are the hand x, y, z axes in the
    world frame (z = approach direction, y = finger closing direction).
    """
    q1, q2, q3, q4, q5 = q
    chain = [
        ((0.0, 0.0, BASE_HEIGHT), _rz(q1)),
        ((0.0, 0.0, SHOULDER_HEIGHT - BASE_HEIGHT), _ry(q2)),
        ((0.0, 0.0, UPPER_ARM), _ry(q3)),
        ((0.0, 0.0, FOREARM), _ry(q4)),
        ((0.0, 0.0, 0.10), _rz(q5)),                 # wrist_roll
        ((0.0, 0.0, WRIST_TO_GRIP - 0.10), _rz(0)),  # tool0 (grip point)
    ]
    pos = [0.0, 0.0, 0.0]
    rot = _rz(0)
    for offset, joint_rot in chain:
        step = _apply(rot, offset)
        pos = [pos[i] + step[i] for i in range(3)]
        rot = _mul(rot, joint_rot)
    return pos, rot


def finger_axis_heading(q):
    """World heading (rad) of the finger closing axis, for checks."""
    _, rot = forward(q)
    return math.atan2(rot[1][1], rot[0][1])
