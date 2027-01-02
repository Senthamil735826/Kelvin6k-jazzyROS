"""Order of work: pick bricks from the supply area and build the structure.

The structure is set by ROS parameters (the user's input, see params.py):
  wall_shape    straight, curve, circle (round the robot), box, rectangle or arch
  wall_columns  bricks per course along the main run (0 = shape default)
  wall_rows     courses high
  wall_depth    rectangle: bricks along the short sides
  wall_radius   curve: bend radius in m (> 0 bends round the robot)
  wall_x/y      centre of the structure (m)
  wall_yaw      direction (deg)
  wall_bond     'running' (half-brick offset, default) or 'stack'
  spare_bricks  extra whole bricks for replacements
  supply_style  'pallet' (default: bricks stacked in layers on pallets; the
                arm takes a top brick), 'pile' (a loose pile on the ground,
                every brick at its own angle) or 'grid' (one per spot on the
                ground)
  wall_brick    brick type (layout.BRICK_TYPES: uk, us, india, de_nf, au,
                v9) or custom:LxWxH[:J] in mm
  custom_points custom shape: wall centre-line corners "x,y; x,y; ..." (m);
                custom_closed true (a house) or false; door_wall
  joint_speed_rpm  top joint speed, rpm (default 1.5 = the real robot, most 8)
  linear_speed  top gripper speed in straight lines, mm/s (default 200, most 800)
  base_speed    top speed of the wheeled base, mm/s (default and most: 200)
  auto_move     false (default): when everything in reach is built, ask to be
                moved (/robot/move_request, the log, the GUI) and wait for a
                move (/robot/base_goal, the move_base command or the GUI);
                true: drive to the next planned position by itself
  fault_test    '' (default), 'shift' or 'drop': spoil one brick on purpose
                to show the repair. 'shift' lays it 3 cm out of line and
                turned 4 deg; 'drop' puts it back on the ground instead of in
                its slot. fault_slot (default 2) picks which slot.

brick_arm.layout turns these into supply positions and slots. The launch
file uses the same function to put the bricks in Gazebo, so they agree.

The arm reads where each brick really is from Gazebo (/model/brick_N/pose):
it detects the brick's angle, turns the gripper to match (the nearer of the
two equivalent wrist turns), picks it there and checks it is centred between
the fingers before locking it; once lifted it measures how the brick sits in
the fingers and corrects for that when it lays it. route.py plans the way:
for every slot the waiting brick it can fetch and lay soonest, and for every
swing the lowest height that clears every brick and pallet on the way.
After every brick, every course and at the end it asks wall_inspector
(/wall/inspect) whether the laid bricks are in their slots. A misplaced or
missing brick is picked up where it really is, re-aligned and laid again; a
brick that has tipped over or can't be reached is replaced with a spare.
"""

import dataclasses
import json
import math
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from builtin_interfaces.msg import Duration as DurationMsg
from rcl_interfaces.msg import ParameterDescriptor
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Point, PoseStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from brick_arm import (drive, grasp, kinematics, layout, models, params, route, stations,
                       tracks)
from brick_arm.inspection import near_structure, pick_hazard
from brick_arm.layout import HOME, PLACE_CLEARANCE

SUPPLY_YAW = 0.0       # supply bricks lie with their long side along world x
GZ_WORLD = 'site'      # the Gazebo world's name (worlds/site.sdf)
TRAY_TOLERANCE = 0.02  # m: a brick this close to its tray spot is on it (version 13)
LOAD_TRIES = 3         # times a brick is put on the tray before giving up (version 13)

# Finger joint values (inner face from the centre line) follow the brick in
# use: open 2 cm outside its side, closed 2 mm outside it.


def gripper_open():
    return layout.FINGER_OPEN


def gripper_closed():
    return round(layout.BRICK_WIDTH / 2 + 0.002, 4)


# Timing comes from route.py (shared with the plan-time estimate).
GRIPPER_TIME = route.GRIPPER_TIME      # s, open or close the fingers
LIMIT_MARGIN = route.LIMIT_MARGIN      # never plan faster than 90% of a motor's limit
FREE_TEST = 0.2       # rad: the wrist turn that checks, at start-up, that the arm can move
FREE_MOVED = 0.05     # rad: it must turn at least this far to count as moving
MAX_TRIES = 3          # attempts per move before the task gives up
PICK_TRIES = 3         # attempts to pick one brick before skipping it
SQUARE_TOL = 0.012     # m: a piece this near square can be gripped either way round
DRIVE_LAG = 0.25       # m: the base this far behind its command = held back; resync
REPAIR_ROUNDS = 3      # inspect-and-repair passes before giving up on a fault
FAULT_SHIFT = (0.0, 0.03, math.radians(4))  # 'shift' test: along, across, turn


class RepairStop(RuntimeError):
    """A fault the robot can't fix safely: the task stops and says why."""


LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

BASE_JOINTS = route.BASE_JOINTS   # slides, chassis heading, four wheels
BASE_SETTLE = route.BASE_SETTLE   # s to wait after the base stops, before the arm moves
MOVE_REMINDER = 60.0              # s between reminders while waiting to be moved
BASE_BODY = stations.BASE_RADIUS  # m: the robot seen from above, tray included (version 13)
MOVE_REQUEST_TOPIC = '/robot/move_request'   # std_msgs/String, JSON (latched)
BASE_GOAL_TOPIC = '/robot/base_goal'         # geometry_msgs/Point: where to drive the base
BASE_POSITION_TOPIC = '/robot/base_position'  # std_msgs/String, JSON (latched)


def base_path_samples(points, speed, steps_per_leg=20):
    """(t, [x, y], [vx, vy]) samples of where the base is while it drives
    through `points` (the first is where it is), each leg with a smooth start
    and stop. The robot itself drives with route.drive_samples, which adds
    the turns on the spot and the wheels."""
    out, t0 = [], 0.0
    for a, b in zip(points, points[1:]):
        d = math.dist(a, b)
        if d < 1e-6:
            continue
        duration = max(0.5, d / speed.base * route.PROFILE_PEAK)
        for i in range(0 if not out else 1, steps_per_leg + 1):
            tau = i / steps_per_leg
            s_, ds = route.profile(tau)
            pos = [a[0] + (b[0] - a[0]) * s_, a[1] + (b[1] - a[1]) * s_]
            vel = [(b[0] - a[0]) * ds / duration, (b[1] - a[1]) * ds / duration]
            out.append((t0 + tau * duration, pos, vel))
        t0 += duration
    return out


# ------------------------------------------------------- path generation

def _min_jerk(tau):
    """Position and velocity share at tau in [0, 1]: route.profile, a smooth
    trapezoid (speed up, top speed, slow down)."""
    return route.profile(tau)


def _duration_msg(seconds):
    sec = int(seconds)
    return DurationMsg(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


def joint_path(q_from, q_to, duration, steps=40):
    """Smooth joint-space move. Returns a list of (t, positions, velocities)."""
    out = []
    for i in range(steps + 1):
        tau = i / steps
        s, ds = _min_jerk(tau)
        pos = [a + (b - a) * s for a, b in zip(q_from, q_to)]
        vel = [(b - a) * ds / duration for a, b in zip(q_from, q_to)]
        out.append((tau * duration, pos, vel))
    return out


def linear_path(p_from, p_to, duration, yaw=SUPPLY_YAW, steps=30):
    """Straight-line move of the grip point, gripper kept pointing down at
    exactly the physical heading `yaw` (kinematics.inverse_heading)."""
    times, qs = [], []
    for i in range(steps + 1):
        tau = i / steps
        s, _ = _min_jerk(tau)
        p = [a + (b - a) * s for a, b in zip(p_from, p_to)]
        times.append(tau * duration)
        q = list(kinematics.inverse_heading(*p, yaw))
        if qs:                       # keep the wrist turn continuous
            q[4] = qs[-1][4] + math.atan2(math.sin(q[4] - qs[-1][4]), math.cos(q[4] - qs[-1][4]))
        qs.append(tuple(q))
    out = []
    for i, (t, q) in enumerate(zip(times, qs)):
        if i == 0 or i == steps:
            vel = [0.0] * len(q)
        else:
            dt = times[i + 1] - times[i - 1]
            vel = [(b - a) / dt for a, b in zip(qs[i - 1], qs[i + 1])]
        out.append((t, list(q), vel))
    return out


def to_trajectory(joint_names, path):
    traj = JointTrajectory()
    traj.joint_names = list(joint_names)
    for t, pos, vel in path:
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in pos]
        pt.velocities = [float(v) for v in vel]
        pt.time_from_start = _duration_msg(t)
        traj.points.append(pt)
    return traj


# -------------------------------------------------------------------- node

class BrickPlacer(Node):

    def __init__(self):
        super().__init__('brick_place')
        any_type = ParameterDescriptor(dynamic_typing=True)  # accept 1 or 1.0
        self.speed = route.Speed(
            float(self.declare_parameter('joint_speed_rpm', route.REAL_JOINT_RPM,
                                         any_type).value),
            float(self.declare_parameter('linear_speed', route.REAL_LINEAR_MM_S,
                                         any_type).value),
            float(self.declare_parameter('base_speed', route.REAL_BASE_MM_S, any_type).value))
        if self.speed.problem():
            raise layout.LayoutError(self.speed.problem())
        self.fault_test = str(self.declare_parameter('fault_test', '', any_type).value)
        self.fault_slot = int(self.declare_parameter('fault_slot', 2, any_type).value)
        # mortar: once the inspector has passed a laid brick it is held where
        # it lies (like mortar setting), so the finished part of the structure
        # costs the physics nothing and can't be knocked out of line.
        self.mortar = bool(self.declare_parameter('mortar', True, any_type).value)
        if self.fault_test not in ('', 'none', 'shift', 'drop'):
            raise layout.LayoutError("fault_test must be '', 'shift' or 'drop'")
        # auto_move: drive the base to the next position by itself when
        # everything in reach is built (for tests and demos); otherwise it
        # asks for a move and waits until a person moves it.
        self.auto_move = bool(self.declare_parameter('auto_move', False, any_type).value)
        # start_slot (version 12): the brick to start building from (1-based
        # slot number, as the window numbers them); 0 = the robot chooses.
        self.start_slot = int(self.declare_parameter('start_slot', 0, any_type).value)
        # Raises layout.LayoutError with a readable reason if it can't be built.
        # self.world: the plan in site coordinates; self.layout: the same seen
        # from where the base stands now (the arm's own frame).
        self.world = params.plan_from_node(self)
        self.base = (0.0, 0.0)
        self.heading = 0.0            # the chassis's heading (rad), from chassis_yaw
        self.layout = self.world
        self.prereq = stations.prerequisites(self.world.slots)
        self.base_goal = None
        self._goal_lock = threading.Lock()
        self.base_client = ActionClient(self, FollowJointTrajectory,
                                        '/base_controller/follow_joint_trajectory')
        self.move_pub = self.create_publisher(String, MOVE_REQUEST_TOPIC, LATCHED)
        self.base_pub = self.create_publisher(String, BASE_POSITION_TOPIC, LATCHED)
        self.create_subscription(Point, BASE_GOAL_TOPIC, self._on_base_goal, 10)
        # Version 11: driving by hand (drive.py): the words come while a key is held.
        self.drive_word, self.drive_stamp = 'stop', 0.0
        # Version 12: driving by hand at drive_mm_s of the wall clock, set
        # live with + / - (or the window's slider); realtime measures how
        # fast Gazebo runs, so the speed you set is the speed you see.
        self.drive_mm_s = drive.clamp_speed(self.speed.base_mm_s)
        self.realtime = drive.RealTime()
        self.drive_wanted = False      # a drive key was pressed (kept until handled)
        self.build_here = False        # "B": build from where the robot stands
        self.create_subscription(String, drive.DRIVE_TOPIC, self._on_drive, 20)
        self.base_traj_pub = self.create_publisher(JointTrajectory,
                                                   '/base_controller/joint_trajectory', 10)

        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    '/gripper_controller/follow_joint_trajectory')
        self.attach_pubs = {}
        self.detach_pubs = {}
        for n in range(1, self.layout.supply_count + 1):
            self.attach_pubs[n] = self.create_publisher(Empty, f'/brick_{n}/attach', 10)
            self.detach_pubs[n] = self.create_publisher(Empty, f'/brick_{n}/detach', 10)
        # Every supply brick starts held still where it lies (models.anchor_model).
        self.hold_pubs = {n: self.create_publisher(Empty, models.hold_topic(n), 10)
                          for n in range(1, self.layout.supply_count + 1)}
        self.free_pubs = {n: self.create_publisher(Empty, models.free_topic(n), 10)
                          for n in range(1, self.layout.supply_count + 1)}
        self.anchored = set(self.hold_pubs)     # bricks held where they lie
        # Version 13 (supply 'tray'): the bricks ride on a tray on the robot.
        # self.tray: tray spot (layout.tray_cells index) -> brick locked there;
        # self.depot: bricks still on the delivery pallets, in loading order.
        self.tray_mode = self.world.supply_style == 'tray'
        self.tray = {}
        self.depot = []
        self.tray_loaded = False       # "R": a person says the tray is loaded
        self.tray_attach_pubs, self.tray_detach_pubs = {}, {}
        if self.tray_mode:
            for n in range(1, self.layout.supply_count + 1):
                self.tray_attach_pubs[n] = self.create_publisher(
                    Empty, models.tray_attach_topic(n), 10)
                self.tray_detach_pubs[n] = self.create_publisher(
                    Empty, models.tray_detach_topic(n), 10)
            self.tray = dict(enumerate(self.world.tray))
            self.depot = [n for p in self.world.pallets for n in p.bricks]
            # The bricks that start on the tray have no anchor joint
            # (models.anchor_model): their tray lock holds them from the start.
            self.anchored -= set(self.world.tray)

        self._joint_state = None
        self._js_lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)

        self.brick_poses = {}
        self.pose_stamps = {}       # n -> simulation time of brick_poses[n]
        self._pose_lock = threading.Lock()
        for n in range(1, self.layout.supply_count + 1):
            self.create_subscription(
                PoseStamped, f'/model/brick_{n}/pose',
                lambda msg, n=n: self._on_pose(n, msg), 10)
        self.q = None  # last commanded arm position
        self.last_pick_problem = None
        self.held = None            # how the brick in the fingers sits (grasp.py)
        self.carry_z = None         # height the held brick is carried at (route.py)
        self.pick_blocked = False   # last pick refused only for now (something in the way)
        self.fingers_open = False   # skip opening fingers that are already open
        self.holding = None         # brick locked to the gripper, if any
        self.last_release = None    # (grip point, heading) right after the last brick laid
        # Which brick is in which slot, shared with wall_inspector.
        self.assignments = {}          # slot index (0-based) -> brick number
        self.assign_pub = self.create_publisher(String, '/wall/assignments', LATCHED)
        self.inspector = self.create_client(Trigger, '/wall/inspect')

    # ------------------------------------------------------------ helpers
    def _on_joint_state(self, msg):
        with self._js_lock:
            self._joint_state = dict(zip(msg.name, msg.position))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0:
            self.realtime.feed(stamp, time.monotonic())

    def _base_speed_now(self, real_mm_s=None):
        """route.Speed for the base in simulated time that drives at
        real_mm_s (default: the build speed's base speed) by the wall clock,
        as fast as Gazebo runs now (version 12)."""
        want = self.speed.base_mm_s if real_mm_s is None else real_mm_s
        return drive.drive_speed(self.speed, want, self.realtime.factor())[0]

    def _wait_future(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise TimeoutError('timed out waiting for the controller')
        return future.result()

    def _t(self, seconds, floor):
        """A short wait (a brick settling, a lock taking hold): `floor` s,
        whatever the arm's speed (route.scaled)."""
        return route.scaled(seconds, self.speed, floor)

    def _sleep(self, seconds):
        """Sleep in simulation time."""
        self.get_clock().sleep_for(Duration(seconds=seconds))

    def _send(self, client, traj):
        """Run one trajectory. Returns None on success, else the reason."""
        duration = traj.points[-1].time_from_start
        seconds = duration.sec + duration.nanosec * 1e-9
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        try:
            handle = self._wait_future(client.send_goal_async(goal), 30.0)
        except TimeoutError:
            return 'the controller did not answer the goal'
        if not handle.accepted:
            return 'the controller rejected the goal'
        # Generous wall-clock limit: a slow computer may run far below real time.
        try:
            result = self._wait_future(handle.get_result_async(), 20 * seconds + 120)
        except TimeoutError:
            handle.cancel_goal_async()
            return 'the move took far too long'
        code = result.result.error_code
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            return f'controller error {code}: {result.result.error_string or "no detail"}'
        return None

    def _run_arm(self, traj, q_goal):
        """Send an arm trajectory; on failure re-plan from where the arm
        actually is and try again, so one bad move never freezes the task."""
        for attempt in range(1, MAX_TRIES + 1):
            reason = self._send(self.arm, traj)
            if reason is None:
                self.q = list(q_goal)
                return
            self.get_logger().warn(f'arm move failed ({reason}); '
                                   f'retry {attempt}/{MAX_TRIES - 1} from the current position'
                                   if attempt < MAX_TRIES else f'arm move failed ({reason})')
            # A brick lock left over from start-up (Gazebo creates them all
            # locked) would hold the arm back: release every brick it is not
            # meant to be holding before trying again.
            on_tray = set(self.tray.values())
            for n, pub in self.detach_pubs.items():
                if n != self.holding:
                    pub.publish(Empty())
                if n not in self.anchored:       # and anything that should be loose
                    self.free_pubs[n].publish(Empty())
                if n in self.tray_detach_pubs and n not in on_tray:
                    # version 13: off the tray (the brick in the gripper too)
                    self.tray_detach_pubs[n].publish(Empty())
            self._sleep(0.5)
            self.q = self.current_arm_position()
            here = kinematics.forward(self.q)[0]
            self.get_logger().warn(
                f'the arm is at {[round(v, 3) for v in self.q]} (gripper at '
                f'{tuple(round(v, 3) for v in here)}), asked for '
                f'{[round(v, 3) for v in q_goal]}')
            traj = self._joint_traj(self.q, q_goal)
        raise RuntimeError(f'the arm could not reach {[round(v, 3) for v in q_goal]}')

    def _wrist_test(self):
        """Turn the wrist a little and back. True if the arm really moved
        (the gripper only turns on the spot, so this touches nothing)."""
        q0 = self.current_arm_position()
        q1 = list(q0)
        q1[4] += FREE_TEST if q0[4] < 0 else -FREE_TEST
        self._send(self.arm, self._joint_traj(q0, q1))
        moved = abs(self.current_arm_position()[4] - q0[4]) > FREE_MOVED
        if moved:              # and back: both ways must work
            self._send(self.arm, self._joint_traj(self.current_arm_position(), q0))
            moved = abs(self.current_arm_position()[4] - q0[4]) < FREE_MOVED
        self.q = self.current_arm_position()
        return moved

    def arm_is_free(self):
        """Version 12.1: before building, check the arm can move at all.

        Gazebo creates every brick lock on the gripper at start-up, and every
        waiting brick is also held to the fixed supply anchor. If one gripper
        lock is not released (the start-up was busy, for example with the
        Gazebo window open and a big heap), the arm is joined through that
        brick to something fixed and cannot move at all: every move then
        fails after a long wait. So: try a small wrist turn; if it does not
        move, release every lock, let the waiting bricks go and hold them
        again where they lie, and try once more. If it still cannot move,
        stop and say so (nothing has been built yet)."""
        log = self.get_logger()
        if self._wrist_test():
            log.info('start-up check: the arm moves freely')
            return True
        log.warn('start-up check: the arm did not move: a brick lock left over from start-up '
                 'may be holding it. Releasing every lock and trying again')
        for pub in self.detach_pubs.values():
            pub.publish(Empty())
        for n in self.anchored:
            self.free_pubs[n].publish(Empty())
        self._sleep(0.5)
        for n in self.anchored:
            self.hold_pubs[n].publish(Empty())
        self._sleep(0.5)
        if self._wrist_test():
            log.info('start-up check: the arm moves freely now')
            return True
        log.error('STOPPED before building: the arm cannot move at all. In Gazebo it is still '
                  'joined to a brick from start-up (a brick lock that was not released). '
                  'Nothing has been built. Close Gazebo and launch again; with a big heap, '
                  'launching without the Gazebo window (gui:=false) or using pallets makes '
                  'the start-up lighter.')
        return False

    # ------------------------------------------------------------ motions
    def current_arm_position(self):
        while rclpy.ok():
            with self._js_lock:
                js = self._joint_state
            if js and all(n in js for n in kinematics.JOINT_NAMES):
                return [js[n] for n in kinematics.JOINT_NAMES]
            self.get_logger().info('waiting for /joint_states ...', throttle_duration_sec=5.0)
            self._sleep(0.2)
        raise RuntimeError('shut down while waiting for joint states')

    def _joint_limit(self, name):
        """Top speed to plan for one joint (route.joint_speed): the joint
        speed setting (1.5 rpm real, up to 8), capped at LIMIT_MARGIN of its
        motor limit."""
        return route.joint_speed(name, self.speed)

    def _joint_traj(self, q_from, q_goal):
        # The move runs at PROFILE_PEAK x its average speed in the middle, so
        # the joint that turns furthest sets the time (route.swing_time).
        duration = route.swing_time(q_from, q_goal, self.speed)
        return to_trajectory(kinematics.JOINT_NAMES, joint_path(q_from, q_goal, duration))

    def move_joints(self, q_goal):
        # Always start from the measured position, so the first move works
        # whatever pose the arm settled in after spawning.
        self.q = self.current_arm_position() if self.q is None else self.q
        self._run_arm(self._joint_traj(self.q, q_goal), q_goal)

    def move_to(self, x, y, z, yaw=SUPPLY_YAW):
        """Joint-space swing to a point with the gripper pointing down at
        exactly the physical heading `yaw`."""
        self.move_joints(kinematics.inverse_heading(x, y, z, yaw))

    def move_linear(self, p_from, p_to, yaw=SUPPLY_YAW, floor=route.LINEAR_FLOOR):
        duration = route.linear_time(p_from, p_to, self.speed, floor, yaw=yaw)
        path = linear_path(p_from, p_to, duration, yaw=yaw)
        # Slow down if any joint would still go past its top speed on this line.
        over = max(abs(v) / self._joint_limit(name)
                   for _, _, vel in path
                   for name, v in zip(kinematics.JOINT_NAMES, vel))
        if over > 1.0:
            path = linear_path(p_from, p_to, duration * over * 1.05, yaw=yaw)
        self._run_arm(to_trajectory(kinematics.JOINT_NAMES, path), path[-1][1])

    def set_gripper(self, opening):
        if opening == gripper_open() and self.fingers_open:
            return
        self.fingers_open = False
        traj = to_trajectory(['left_finger_joint', 'right_finger_joint'],
                             [(self._t(GRIPPER_TIME, route.GRIPPER_FLOOR), [opening, opening],
                               [0.0, 0.0])])
        for attempt in range(MAX_TRIES):
            reason = self._send(self.gripper, traj)
            if reason is None:
                self.fingers_open = opening == gripper_open()
                return
            self.get_logger().warn(f'gripper move failed ({reason})')
            self._sleep(0.5)
        raise RuntimeError('the gripper could not move')

    def lock(self, n):
        self.holding = n
        self.attach_pubs[n].publish(Empty())
        self._sleep(self._t(0.3, 0.1))

    def unlock(self, n):
        self.holding = None
        self.detach_pubs[n].publish(Empty())
        self._sleep(self._t(0.3, 0.1))

    def free(self, n, again=False):
        """Let brick n go from where it is held (waiting supply, or set in
        the structure) so the arm can pick it. Sent three times: in a long
        build a single release was once missed and the arm then could not
        lift the brick. again=True sends it once more (freeing a brick that
        is already free does nothing)."""
        if n in self.anchored or again:
            sends = 3 if n in self.anchored else 1
            self.anchored.discard(n)
            for _ in range(sends):
                self.free_pubs[n].publish(Empty())
                self._sleep(0.02)
        spot = self._tray_spot(n)
        if spot is not None or (again and n in self.tray_detach_pubs):
            # Version 13: off the tray lock too (it no longer rides along).
            self.tray.pop(spot, None)
            for _ in range(1 if again else 3):
                self.tray_detach_pubs[n].publish(Empty())
                self._sleep(0.02)

    # ------------------------------------------------- the tray (version 13)
    def _tray_spot(self, n):
        """The tray spot brick n is locked on, or None."""
        return next((k for k, b in self.tray.items() if b == n), None)

    def _tray_attach(self, n, spot):
        self.tray[spot] = n
        for _ in range(3):
            self.tray_attach_pubs[n].publish(Empty())
            self._sleep(0.02)

    def load_start_tray(self):
        """The bricks that start on the tray are held by their tray lock,
        made by Gazebo when the robot appeared with them on their spots
        (start_physics keeps it; they have no anchor joint). Check they lie
        where they should; stop if not (nothing has been built yet)."""
        log = self.get_logger()
        cells = layout.tray_cells()
        bx, by = self.measured_base()
        off = []
        for spot, n in self.tray.items():
            pose = self._site_pose(n, timeout=2.0)
            dx, dy, z = cells[spot]
            if pose is None or math.dist(pose[:3], (bx + dx, by + dy, z)) > TRAY_TOLERANCE:
                off.append(n)
        if off:
            log.error(f'STOPPED before building: brick(s) {off} are not on their tray spots '
                      f'(the tray lock did not hold them). Nothing has been built. Close '
                      f'Gazebo and launch again.')
            return False
        log.info(f'tray: {len(self.tray)} brick(s) on the robot, '
                 f'{len(self.depot)} at the delivery pallets')
        return True

    def _teleport(self, n, x, y, z, yaw):
        """Simulation only: put brick n at (x, y, z, yaw) in Gazebo (stands in
        for the person who carries it to the tray). True if Gazebo said yes."""
        req = (f'name: "{models.brick_name(n)}", position: {{x: {x:.4f}, y: {y:.4f}, '
               f'z: {z:.4f}}}, orientation: {{z: {math.sin(yaw / 2):.6f}, '
               f'w: {math.cos(yaw / 2):.6f}}}')
        # A busy simulation can answer late: wait long enough, and the caller
        # checks where the brick really is whatever the answer was.
        t0 = time.monotonic()
        try:
            out = subprocess.run(
                ['gz', 'service', '-s', f'/world/{GZ_WORLD}/set_pose', '--reqtype',
                 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '15000',
                 '--req', req], capture_output=True, text=True, timeout=25)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().warn(f'brick {n}: could not be moved in Gazebo ({exc})')
            return False
        ok = 'true' in out.stdout.lower()
        if not ok:
            self.get_logger().warn(f'brick {n}: Gazebo did not answer yes in '
                                   f'{time.monotonic() - t0:.1f} s: '
                                   f'{(out.stdout + out.stderr).strip()[:160] or "no answer"}')
        return ok

    def tray_has_brick_for(self, i):
        slot = self.layout.slots[i]
        return any(self._fits(b, slot) for b in self.tray.values())

    def load_tray(self, todo, waiting):
        """Version 13: the tray has no brick for what is to be laid next:
        stop with the arm folded and ask for it to be loaded from the
        delivery pallets (LOAD THE TRAY). Wait for 'loaded' (R in the
        window) or, with auto_move, go on by itself. In the simulation the
        loading is done by putting the bricks on the free tray spots. True
        once the tray has a brick for the next piece."""
        log = self.get_logger()
        free = [k for k in range(layout.tray_capacity()) if k not in self.tray]
        depot = [b for b in self.depot if b in waiting]
        load = []
        for i in todo:                         # in the order they will be needed
            if len(load) == len(free):
                break
            slot = self.layout.slots[i]
            b = next((b for b in depot if b not in load and self._fits(b, slot)), None)
            if b is not None:
                load.append(b)
        if not load:
            log.error('LOAD THE TRAY: the tray is full of bricks that do not fit the next '
                      'piece; stopping' if not free else
                      'LOAD THE TRAY: no brick for the rest is left at the delivery pallets '
                      'either; stopping')
            return False
        self.set_gripper(gripper_open())
        self.move_to(*HOME)
        self.square_up()
        self._take_flag('tray_loaded')
        log.warn(f'LOAD THE TRAY: the tray on the robot has no brick for the next piece. '
                 f'Load {len(load)} brick(s) from the delivery pallets onto it '
                 f'({len(depot)} there), then press R in the window (or: ros2 topic pub --once '
                 f'{drive.DRIVE_TOPIC} std_msgs/msg/String "data: loaded")')
        self.move_pub.publish(String(data=json.dumps(
            {'tray': True, 'load': len(load), 'depot': len(depot)})))
        last_note = time.monotonic()
        loaded = self.auto_move
        if loaded:
            log.info('auto_move: the tray is loaded by itself')
        while not loaded:
            loaded = self._take_flag('tray_loaded')
            if loaded:
                break
            if not rclpy.ok():
                return False
            if time.monotonic() - last_note > MOVE_REMINDER:
                last_note = time.monotonic()
                log.warn('still waiting for the tray to be loaded (press R when it is)')
            time.sleep(0.1)
        # Simulation: carry each brick to its spot on the tray and lock it there.
        spots = layout.tray_spots(load, free)
        cells = layout.tray_cells()
        bx, by = self.measured_base()
        moved = []
        for n in sorted(load, key=spots.get):     # bottom spot first
            dx, dy, z = cells[spots[n]]
            goal = (bx + dx, by + dy, z)
            # Off the delivery pallet, onto its spot, and only locked to the
            # tray once it is seen lying there: a brick still held by the
            # pallet's anchor and locked to the robot would join the robot to
            # a fixed point.
            on = False
            for _ in range(LOAD_TRIES):
                self.free(n, again=True)
                self._sleep(0.5)
                # Its answer may be lost while the move still happens, so the
                # brick's own pose decides (always the same spot, so a late
                # move can never land on another brick).
                self._teleport(n, goal[0], goal[1], z + 0.002, layout.TRAY_YAW)
                self._sleep(0.6)
                pose = self._site_pose(n, timeout=3.0, fresh=True)
                if pose is not None and math.dist(pose[:3], goal) < TRAY_TOLERANCE:
                    on = True
                    break
                log.warn(f'brick {n}: not on its tray spot after the move: at '
                         f'{tuple(round(v, 3) for v in pose[:3]) if pose else "unknown"}, '
                         f'spot {tuple(round(v, 3) for v in goal)}')
            if on:
                self._tray_attach(n, spots[n])
                self.depot.remove(n)
                moved.append(n)
            else:
                pose = self._site_pose(n, timeout=3.0, fresh=True)
                home = self.world.supply_pose(n)[:3]
                if pose is not None and math.dist(pose[:3], home) > TRAY_TOLERANCE * 3:
                    # Neither on its spot nor on its pallet (maybe loose on the
                    # robot): driving off with it is not safe.
                    log.error(f'STOPPED: brick {n} lies loose at '
                              f'{tuple(round(v, 3) for v in pose[:3])}, not on its tray spot '
                              f'nor on its delivery pallet. Take it off (or put it on its '
                              f'pallet) before building on; the robot does not drive with '
                              f'a loose brick.')
                    self.move_pub.publish(String(data=json.dumps({'tray': False})))
                    return False
                log.warn(f'brick {n} could not be put on the tray; it stays at the delivery '
                         f'pallets')
        self._sleep(0.3)
        self.move_pub.publish(String(data=json.dumps({'tray': False})))
        log.info(f'tray loaded: {len(moved)} brick(s) on the robot, '
                 f'{len(self.depot)} left at the delivery pallets')
        return bool(moved) and any(self.tray_has_brick_for(i) for i in todo)

    def hold(self, bricks):
        """Hold these laid bricks where they lie (mortar set)."""
        for n in bricks:
            if n not in self.anchored and n != self.holding:
                self.anchored.add(n)
                self.hold_pubs[n].publish(Empty())

    def release_all_bricks(self):
        """Gazebo creates every DetachableJoint at start-up; undo that."""
        deadline = self.get_clock().now() + Duration(seconds=15.0)
        while self.get_clock().now() < deadline:
            if all(p.get_subscription_count() > 0 for p in self.detach_pubs.values()):
                break
            self._sleep(0.2)
        else:
            self.get_logger().warn('lock bridge not seen yet; sending detach anyway')
        # Gazebo creates the locks over a few seconds, so keep releasing for 3 s.
        for _ in range(15):
            for pub in self.detach_pubs.values():
                pub.publish(Empty())
            on_tray = set(self.tray.values())               # version 13
            for n, pub in self.tray_detach_pubs.items():
                if n not in on_tray:
                    pub.publish(Empty())
            self._sleep(0.2)

    # ------------------------------------------------------- brick poses
    def _on_pose(self, n, msg):
        t, r = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y * r.y + r.z * r.z))
        up = 1 - 2 * (r.x * r.x + r.y * r.y)   # 1.0 = lying flat
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._pose_lock:
            self.brick_poses[n] = (t.x, t.y, t.z, yaw, up)
            self.pose_stamps[n] = stamp

    def brick_pose(self, n, timeout=5.0, fresh=False):
        """Latest (x, y, z, yaw, up) of brick n from Gazebo, or None.
        fresh: wait for a pose measured after this call (simulation time),
        so a pose from before the last move is never used; if none comes in
        `timeout` s, the latest one."""
        since = self.get_clock().now().nanoseconds * 1e-9 if fresh else None
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            with self._pose_lock:
                pose = self.brick_poses.get(n)
                stamp = self.pose_stamps.get(n, -1.0)
            if pose is not None and (since is None or stamp >= since):
                return self._local(pose)
            if time.monotonic() > deadline:
                return self._local(pose)
            time.sleep(0.01)
        return None

    def _site_pose(self, n, timeout=5.0, fresh=False):
        """brick_pose in site coordinates (not seen from the base): for the
        tray checks, whose spots are in site coordinates."""
        pose = self.brick_pose(n, timeout=timeout, fresh=fresh)
        if pose is None:
            return None
        return (pose[0] + self.base[0], pose[1] + self.base[1]) + tuple(pose[2:])

    def _local(self, pose):
        """A pose in site coordinates, seen from where the base stands."""
        if pose is None or (not self.base[0] and not self.base[1]):
            return pose
        return (pose[0] - self.base[0], pose[1] - self.base[1]) + tuple(pose[2:])

    @staticmethod
    def _angle_diff(a, b, square=False):
        """Smallest difference between two brick headings (a brick looks the
        same turned 180 deg; a square half brick turned 90 deg)."""
        period = math.pi / 2 if square else math.pi
        return abs((a - b + period / 2) % period - period / 2)

    def _centred(self, pose, grip, yaw, square=False):
        bx, by, bz, byaw, _ = pose
        return (math.hypot(bx - grip[0], by - grip[1]) < 0.025
                and abs(bz - grip[2]) < 0.03
                and self._angle_diff(byaw, yaw, square) < math.radians(10))

    def _poses(self):
        with self._pose_lock:
            poses = dict(self.brick_poses)
        return {n: self._local(p) for n, p in poses.items()}

    def _obstacles(self, skip=()):
        """Everything the arm must pass over: every brick at its real pose
        (except `skip`) and the pallet boards."""
        return (route.brick_obstacles(self._poses(), self._lengths(), skip)
                + route.pallet_obstacles(self.layout))

    def pick_brick(self, n, travel_z, tries=PICK_TRIES, slot=None):
        """Pick brick n where it really is (grasp.py decides how). True once
        it is locked centred in the fingers and lifted; the way it sits in the
        fingers is kept in self.held and the carry height in self.carry_z for
        place_in_slot. travel_z is the highest the arm ever needs to go;
        route.py finds the lowest height that is clear for each swing (to
        the brick, and with it to `slot`, the layout slot it is for)."""
        log = self.get_logger()
        planned = self.layout.supply[n - 1] if n <= len(self.layout.supply) else None
        if self.tray_mode:            # version 13: where it lies on the tray, seen from the base
            spot = self._tray_spot(n)
            planned = layout.tray_cells()[spot][:2] if spot is not None else None
        self.held = None
        self.pick_blocked = False
        self.free(n)
        attempt = 0
        while attempt < tries:
            attempt += 1
            pose = self.brick_pose(n, timeout=1.0)
            if pose is None:
                log.warn(f'brick {n}: Gazebo does not report where it is; not picking '
                         f'it blind')
                self.last_pick_problem = f'brick {n} is not seen in Gazebo'
                return False
            # 1. Detect: where it lies and at what angle; can it be gripped?
            g, why = grasp.plan_grasp(pose, travel_z, planned)
            if g is None:
                log.warn(f'brick {n}: not picked: {why}')
                self.last_pick_problem = f'brick {n}: {why}'
                return False
            poses = self._poses()
            poses[n] = pose
            hazard = pick_hazard(n, poses, self._lengths())
            if hazard:
                log.warn(f'brick {n}: not safe to pick now: {hazard}')
                self.last_pick_problem = hazard
                self.pick_blocked = True
                return False
            # 2. Correct: turn the gripper to the brick's angle, whichever of
            # the two equivalent wrist turns is nearer, and swing over it at
            # the lowest height that clears everything on the way.
            self.q = self.current_arm_position() if self.q is None else self.q
            x, y, z = g.grip
            heading, q_hover = route.best_heading(x, y, g.hover[2], g.yaw, self.q, self.speed,
                                                  also=(g.grip, (x, y, travel_z)))
            target = next(o for o in self._obstacles() if o.what == f'brick {n}')
            h, q_above = route.travel_height(
                self.q, (x, y), heading, g.hover[2] + route.HOVER_ROOM, travel_z,
                self._obstacles(), (target,))
            note = (g.note.split(' -> ')[0] + f' -> gripper turned to '
                    f'{math.degrees(heading):.1f} deg (wrist {math.degrees(q_hover[4]):.0f} '
                    f'deg, the nearer way round), straight down from {h:.2f} m')
            g = dataclasses.replace(g, yaw=heading, wrist=q_hover[4], above=(x, y, h), note=note)
            log.info(f'brick {n} (try {attempt}/{tries}): {g.note}')
            self.move_joints(q_above)
            self.set_gripper(gripper_open())
            # Look again from right above it: if the brick has moved, start
            # over from its new pose (the next try plans a new approach);
            # if not, go straight down onto it in one move.
            again = self.brick_pose(n, timeout=2.0, fresh=True)
            if again is not None and grasp.moved(pose, again):
                log.warn(f'brick {n}: moved while the arm came over, re-planning')
                continue
            self.move_linear(g.above, g.grip, g.yaw)
            self.free(n, again=True)
            self.set_gripper(gripper_closed())
            self._sleep(self._t(0.3, 0.1))
            now = self.brick_pose(n, timeout=2.0, fresh=True)
            square = layout.turn_period(self.layout.piece_length(n)) < math.pi
            if now is not None and self._centred(now, g.grip, g.yaw, square):
                self.lock(n)
                # Lift only as high as the swing to its slot needs.
                carry = travel_z
                if slot is not None:
                    gz = slot.z + PLACE_CLEARANCE
                    carry = route.carry_height((x, y), g.yaw, (slot.x, slot.y),
                                               max(g.hover[2], gz) + route.HOVER_ROOM,
                                               travel_z, self._obstacles(skip=(n,)))
                lifted = (x, y, carry)
                self.move_linear(g.grip, lifted, g.yaw)
                self.carry_z = carry
                self._sleep(self._t(0.3, 0.1))
                # 3. Measure how it sits in the fingers (gripper frame), so
                # place_in_slot can take that out.
                held = self.brick_pose(n, timeout=2.0, fresh=True)
                period = layout.turn_period(self.layout.piece_length(n))
                self.held = grasp.held_offset(held, lifted, g.yaw, period) if held else None
                if held is not None and self.held is None:
                    log.warn(f'brick {n}: sits too far off-centre in the fingers, '
                             f'putting it back and trying again')
                    self.move_linear(lifted, g.grip, g.yaw)
                    self.unlock(n)
                    self.set_gripper(gripper_open())
                    self.move_linear(g.grip, lifted, g.yaw)
                    continue
                if self.held:
                    along, across, dz, turn = self.held
                    log.info(f'brick {n}: held {along * 1000:+.1f} / {across * 1000:+.1f} mm, '
                             f'{math.degrees(turn):+.1f} deg off the gripper centre; '
                             f'corrected when it is laid')
                return True
            log.warn(f'brick {n}: not centred between the fingers, retrying')
            self.set_gripper(gripper_open())
            self.move_linear(g.grip, g.above, g.yaw)
        self.last_pick_problem = f'brick {n} could not be gripped in {tries} tries'
        return False

    # ------------------------------------------------------- inspection
    def _publish_assignments(self):
        self.assign_pub.publish(String(data=json.dumps(
            {str(k): v for k, v in self.assignments.items()})))

    def inspect(self):
        """Faults from wall_inspector (list of dicts), or None if it isn't
        running. Waits a moment first so the poses have caught up."""
        if not self.inspector.service_is_ready():
            return None
        self._publish_assignments()
        self._sleep(self._t(0.3, 0.2))
        try:
            res = self._wait_future(self.inspector.call_async(Trigger.Request()), 10.0)
        except TimeoutError:
            self.get_logger().warn('wall_inspector did not answer')
            return None
        return json.loads(res.message)['faults']

    # --------------------------------------------------------------- task
    def _fits(self, n, slot):
        return abs(self.layout.piece_length(n) - slot.length) < 1e-6

    def place_in_slot(self, index, n, shift=None):
        """Lay brick n (held in the gripper at self.carry_z) into slot
        `index`. shift = (along, across, turn) puts it off on purpose."""
        lay = self.layout
        slot = lay.slots[index]
        x, y, yaw = slot.x, slot.y, slot.yaw
        if shift is not None:
            along, across, turn = shift
            x += along * math.cos(yaw) - across * math.sin(yaw)
            y += along * math.sin(yaw) + across * math.cos(yaw)
            yaw += turn
        carry = self.carry_z or lay.travel_z
        # Grip point and gripper heading that put the *brick* on the slot,
        # taking out how it sits in the fingers (measured after the pick).
        # The brick looks the same turned half a turn, so of the two gripper
        # headings that lay it, take the one the wrist reaches sooner.
        best = None
        for k in (0, 1):
            gx, gy, gz, g = grasp.place_target(x, y, slot.z + PLACE_CLEARANCE,
                                               yaw + k * math.pi, getattr(self, 'held', None))
            try:
                q_above = kinematics.inverse_heading(gx, gy, carry, g)
                kinematics.inverse_heading(gx, gy, gz, g)
            except kinematics.UnreachableError:
                continue
            t = route.swing_time(self.q, q_above, self.speed) if self.q else 0.0
            if best is None or t < best[0]:
                best = (t, (gx, gy, gz), g, q_above)
        if best is None:
            raise RuntimeError(f'slot {index + 1} is out of reach for the held brick')
        _, place, g, q_above = best
        place_above = (place[0], place[1], carry)
        self.move_joints(q_above)                    # swing to the structure
        self.move_linear(place_above, place, g, route.PLACE_FLOOR)   # lower into place
        self.unlock(n)                               # unlock, open, lift away
        self.set_gripper(gripper_open())
        up = route.release_height(slot.z, carry)
        self.move_linear(place, (place[0], place[1], up), g)
        self.last_release = ((place[0], place[1], up), g)
        self.held, self.carry_z = None, None
        self.assignments[index] = n
        self._publish_assignments()
        self._sleep(self._t(0.5, 0.1))

    def put_down_elsewhere(self, n):
        """'drop' test: put brick n down on the ground, turned 20 deg, as if it
        had fallen off the structure: on clear ground beside the pallets
        (pallet supply), or at its own supply spot (grid supply)."""
        lay = self.layout
        sx, sy = lay.drop_spot if lay.drop_spot else lay.supply[n - 1]
        z = layout.resting_height(0) + PLACE_CLEARANCE
        turn = math.radians(20)
        # Back up to the full travel height first: the drop spot was chosen
        # clear of everything, the swing to it at that height is always safe.
        here = kinematics.forward(self.q)[0] if self.q else None
        if here is not None and here[2] < lay.travel_z - 1e-3:
            self.move_linear(tuple(here), (here[0], here[1], lay.travel_z),
                             kinematics.gripper_heading(self.q))
        self.move_to(sx, sy, lay.travel_z, yaw=turn)
        self.move_linear((sx, sy, lay.travel_z), (sx, sy, z), turn)
        self.unlock(n)
        self.set_gripper(gripper_open())
        self.move_linear((sx, sy, z), (sx, sy, lay.travel_z), turn)
        self.held, self.carry_z = None, None

    def pick_for_slot(self, index, waiting, label):
        """Pick the waiting brick that fits slot `index` and that the arm can
        fetch and lay soonest (route.rank_bricks); returns its number
        (removed from waiting) or None. A brick that can't be picked safely
        *right now* (another brick on it, no room for the fingers) stays in
        `waiting` for later; one that can't be picked at all is dropped."""
        slot = self.layout.slots[index]
        poses, lengths = self._poses(), self._lengths()
        # Only bricks the arm can get to from where the base stands: one out
        # of reach waits for a later position, it is not given up.
        fits = [b for b in waiting if self._fits(b, slot) and self._in_reach(b, poses)]
        ready = [b for b in fits if b in poses and pick_hazard(b, poses, lengths) is None]
        order = route.rank_bricks(ready, poses, (slot.x, slot.y, slot.z, slot.yaw),
                                  self.q, self.speed) + [b for b in fits if b not in ready]
        for cand in order:
            self.get_logger().info(f'{label} - trying brick {cand}'
                                   + (f' (the quickest of {len(ready)} ready)'
                                      if len(ready) > 1 and cand == order[0] else ''))
            if self.pick_brick(cand, self.layout.travel_z, slot=slot):
                waiting.remove(cand)
                return cand
            if not self.pick_blocked:
                waiting.remove(cand)
            self.get_logger().warn(f'brick {cand} skipped'
                                   + (' for now' if self.pick_blocked else ''))
        return None

    def _in_reach(self, n, poses=None):
        """True if brick n (where Gazebo says it is, else where it was
        delivered) can be picked from where the base stands."""
        if self.tray_mode and self._tray_spot(n) is None:
            return False                  # still at the delivery pallets (version 13)
        pose = (poses or {}).get(n)
        if pose is None and self.tray_mode:
            x, y, z = layout.tray_cells()[self._tray_spot(n)]
            yaw = layout.TRAY_YAW
        elif pose is None:
            x, y, z, yaw = self.layout.supply_pose(n)
        else:
            x, y, z, yaw = pose[:4]
        return all(layout._reachable(x, y, h, yaw)
                   for h in (z, z + layout.PICK_HOVER, self.layout.travel_z))

    def _can_lay(self, i, waiting, poses):
        """True if slot i can be laid now: what it rests on (and what must
        go before it) is laid, it is in reach, and a brick for it is too."""
        if not self.prereq[i] <= set(self.assignments):
            return False
        ws = self.world.slots[i]
        if not stations.reaches(self.base, ws, self.world.travel_z):
            return False
        if stations._dist_to_rect(self.base[0], self.base[1],
                                  list(stations.slot_rect(ws))) < BASE_BODY:
            return False                      # the base stands where it goes (v11)
        slot = self.layout.slots[i]
        if self.tray_mode:
            # Version 13: a brick on the tray, or one that can be loaded on it.
            return any(self._fits(b, slot) for b in waiting)
        return any(self._fits(b, slot) and self._in_reach(b, poses) for b in waiting)

    def _lengths(self):
        return {n: self.layout.piece_length(n)
                for n in range(1, self.layout.supply_count + 1)}

    def repair(self, waiting, courses_done, label):
        """Inspect, then re-lay every faulty brick in a finished course.

        A fault is repaired only when it is safe: nothing built on top of
        it, the brick lies flat, the fingers have room and it can be reached;
        a tipped brick is replaced with a spare only if it lies clear of the
        structure. Anything else raises RepairStop with what needs attention.
        Returns the number of faults left (0 unless the inspector is down)."""
        log = self.get_logger()
        faults = []
        for round_ in range(1, REPAIR_ROUNDS + 1):
            faults = self.inspect()
            if faults is None:
                return 0                       # no inspector: nothing to do
            faults = [f for f in faults if f['course'] < courses_done]
            if not faults:
                if round_ > 1:
                    log.info(f'{label}: all faults repaired')
                if self.mortar:
                    self.hold(self.assignments.values())
                return 0
            for f in sorted(faults, key=lambda f: (f['course'], f['slot'])):
                index, n, kind = f['slot'], f['brick'], f['kind']
                slot = self.layout.slots[index]
                where = (f"{f['offset_mm']} mm and {f['turn_deg']} deg off"
                         if f['offset_mm'] is not None else 'not seen in Gazebo')
                log.warn(f'{label}: slot {index + 1} (course {slot.course + 1}) brick {n} '
                         f'is {kind}, {where}')
                body = stations.slot_rect(slot, 0.01)
                above = [i for i in self.assignments
                         if self.layout.slots[i].course > slot.course
                         and layout.rects_overlap(body, stations.slot_rect(self.layout.slots[i]))]
                if above:
                    raise RepairStop(
                        f'slot {index + 1} (brick {n}) is {kind} but {len(above)} brick(s) '
                        f'are already built above it; lifting it could bring them down. '
                        f'Check the structure by hand.')
                pose = self.brick_pose(n, timeout=1.0)
                obstructs = pose is not None and near_structure(pose, self.layout.slots)
                del self.assignments[index]      # it's no longer counted as laid
                self._publish_assignments()
                got = None
                if kind != 'tipped':
                    log.info(f'repair: picking brick {n} where it really is')
                    self.last_pick_problem = None
                    if self.pick_brick(n, self.layout.travel_z, slot=slot):
                        got = n
                    elif obstructs:
                        raise RepairStop(
                            f'brick {n} for slot {index + 1} is {kind} and lies on or next to '
                            f'the structure, but it can\'t be picked safely: '
                            f'{self.last_pick_problem}. Move it by hand.')
                elif obstructs:
                    raise RepairStop(
                        f'brick {n} for slot {index + 1} has tipped over on or next to the '
                        f'structure; the gripper can only pick flat bricks. Remove it by hand.')
                if got is None:
                    got = self.pick_for_slot(index, waiting,
                                             f'repair: slot {index + 1} needs a spare')
                if got is None:
                    raise RepairStop(
                        f'slot {index + 1} needs a new brick ({kind} brick {n} can\'t be '
                        f'used) and there is no usable spare of length '
                        f'{slot.length * 100:.1f} cm. Add spare_bricks or fix it by hand.')
                log.info(f'repair: laying brick {got} into slot {index + 1} again')
                self.place_in_slot(index, got)
        raise RepairStop(f'{len(faults)} fault(s) still there after {REPAIR_ROUNDS} repair '
                         f'rounds: ' + ', '.join(f"slot {f['slot'] + 1} {f['kind']}"
                                                 for f in faults))

    def _stop_for_attention(self, reason):
        """Stop building, move clear of the structure, and say why."""
        log = self.get_logger()
        log.error(f'STOPPED - needs attention: {reason}')
        log.error(f'{len(self.assignments)}/{self.layout.count} pieces are laid; '
                  f'nothing more will be built. Moving the arm home.')
        try:
            self.set_gripper(gripper_open())
            self.move_to(*HOME)
        except Exception as exc:   # noqa: BLE001 - already stopping
            log.error(f'could not move home: {exc}')

    # ------------------------------------------------------- mobile base
    def _on_base_goal(self, msg):
        with self._goal_lock:
            self.base_goal = (float(msg.x), float(msg.y))
        self.get_logger().info(f'move asked: to ({msg.x:.2f}, {msg.y:.2f}); the arm finishes '
                               f'the brick in hand, folds up, then the base drives')

    def take_goal(self):
        """The newest base goal sent while building, or None (and forget it)."""
        with self._goal_lock:
            goal, self.base_goal = self.base_goal, None
        return goal

    def manual_move(self, goal):
        """Version 10.3: a move asked for while building (the window's keys or
        buttons, or move_base): fold the arm, drive there if the way is clear,
        and carry on building from there. True if the base moved."""
        log = self.get_logger()
        log.info(f'moving the base as asked, to ({goal[0]:.2f}, {goal[1]:.2f}): arm folded')
        self.set_gripper(gripper_open())
        self.move_to(*HOME)
        moved = self.drive_base(goal)
        if moved:
            log.info(f'robot moved to ({self.base[0]:.2f}, {self.base[1]:.2f}): carrying on')
        return moved

    # ------------------------------------------------------- driving by hand (v11)
    def _on_drive(self, msg):
        word, value = drive.parse(msg.data)
        if word is None:
            return
        if word in ('speed',) + drive.SPEED_WORDS:
            with self._goal_lock:
                old = self.drive_mm_s
                self.drive_mm_s = value if word == 'speed' else drive.next_speed(old, word)
                new = self.drive_mm_s
            if abs(new - old) > 1e-6:
                self.get_logger().info(f'driving speed set to {new:g} mm/s (real time)')
            self._publish_base(quiet=True)
            return
        with self._goal_lock:
            if word == 'build':
                self.build_here = True
                return
            if word == 'loaded':             # version 13: the tray was loaded
                self.tray_loaded = True
                return
            self.drive_word, self.drive_stamp = word, time.monotonic()
            if word in drive.MOTION:
                self.drive_wanted = True

    def _held_word(self):
        """The drive word whose key is held now, or None."""
        with self._goal_lock:
            word, stamp = self.drive_word, self.drive_stamp
        if word in drive.MOTION and time.monotonic() - stamp <= drive.HOLD_TIMEOUT:
            return word
        return None

    def _take_flag(self, name):
        with self._goal_lock:
            got = getattr(self, name)
            setattr(self, name, False)
        return got

    def measured_state(self):
        """drive.BaseState from /joint_states."""
        x, y = self.measured_base()
        heading, travel = self.measured_drive()
        return drive.BaseState(x, y, heading, travel)

    def _base_command(self, points):
        """Send the base controller a short trajectory: [(BaseState,
        velocities, seconds)]; it replaces the one before. The last point
        must be at rest (the controller refuses anything else)."""
        traj = JointTrajectory()
        traj.joint_names = list(BASE_JOINTS)
        for state, velocities, seconds in points:
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in state.positions()]
            point.velocities = [float(v) for v in velocities]
            point.time_from_start = _duration_msg(seconds)
            traj.points.append(point)
        self.base_traj_pub.publish(traj)

    def drive_by_hand(self):
        """Move the base while a drive key is held (forwards and backwards
        along its heading, on a curve, or turning on the spot: the tracks'
        speeds, tracks.py), checking the ground ahead before every step; stop
        smoothly when the key is let go. Version 12: at self.drive_mm_s of
        real time (the wall clock), whatever speed Gazebo runs at; the speed
        can be changed while it drives; and every step goes on from where
        the base was *sent* (not from where it measures, which lags behind:
        in 11 that made the base crawl). The arm must already be folded.
        True if the base moved."""
        log = self.get_logger()
        clear = self._keep_clear()
        moving, moved, blocked_note, blocked_word, said = None, False, None, None, None
        cmd, cmd_t, speed_was = None, 0.0, self.speed
        start = None                          # (state, wall time) when this drive began
        idle_since = time.monotonic()         # no key held since (wall clock)
        last_pub = 0.0
        while rclpy.ok():
            word = self._held_word()
            now = self.get_clock().now().nanoseconds * 1e-9
            measured = self.measured_state()
            if moving is None or cmd is None:
                cmd, cmd_t = measured, now
            else:
                # where the last command has taken the base by now
                cmd = drive.step(cmd, moving, max(0.0, now - cmd_t), speed_was)
                cmd_t = now
                lag = math.hypot(cmd.x - measured.x, cmd.y - measured.y)
                if lag > DRIVE_LAG or abs(route.square_turn(measured.heading, cmd.heading)) > 0.3:
                    cmd = measured                # it is held back: start again from it
            factor = self.realtime.factor()
            with self._goal_lock:
                want = self.drive_mm_s
            speed, real = drive.drive_speed(self.speed, want, factor)
            reason = drive.why_blocked(cmd, word, clear, stations.BASE_LIMIT, speed) \
                if word else None
            if word and blocked_note and word == blocked_word:
                reason = blocked_note             # the same key, still held: stay stopped
            if moving and word and word != moving and not reason:
                self._drive_report(start, moving)  # another key: carry on into it
                start = None
            elif word is None or reason:
                if moving:
                    # stop from where the base *is* (its command runs ahead of it)
                    end = drive.step(measured, moving, drive.STOP_TIME * factor / 2, speed_was)
                    self._base_command([(end, [0.0] * len(BASE_JOINTS),
                                         drive.STOP_TIME * factor)])
                    self._drive_report(start, moving)
                    moving, start = None, None
                if reason and reason != blocked_note:
                    log.warn(f'stopped at {drive.describe(measured)}: {reason}')
                    blocked_note, blocked_word = reason, word
                if word is None:
                    # wait a moment for the next key (A after W...) before
                    # leaving: no pause between presses (v12)
                    if time.monotonic() - idle_since > drive.NEXT_KEY_WAIT:
                        break
                else:
                    idle_since = time.monotonic()
                time.sleep(drive.TICK)
                continue
            idle_since = time.monotonic()
            blocked_note = blocked_word = None
            capped = real < want - 1
            note = (word, round(want), capped)
            if note != said:
                said = note
                limit = (f'; Gazebo runs at {factor:.2f} x real time, so the base can do '
                         f'{real:.0f} mm/s of real time at most') if capped else ''
                log.info(f'driving {word.replace("_", " and ")} from {drive.describe(measured)} '
                         f'at {min(want, real):.0f} mm/s real time{limit} (hold the key; let '
                         f'go to stop; + / - change the speed)')
            if start is None:
                start = (measured, time.monotonic())
            # On at full speed for a moment, then a smooth stop just beyond:
            # the next word replaces it long before the stop, so the base
            # keeps going while the key is held, and stops by itself if the
            # words stop coming (a dead-man's handle in the controller too).
            # The horizon is in simulated seconds: 3 TICKs of the wall clock.
            ahead = 3 * drive.TICK * factor
            stop = drive.STOP_TIME * factor
            target = drive.step(cmd, word, ahead, speed)
            rest = drive.step(cmd, word, ahead + stop / 2, speed)
            self._base_command([(target, drive.velocities(target, word, speed), ahead),
                                (rest, [0.0] * len(BASE_JOINTS), ahead + stop)])
            moving, moved, speed_was = word, True, speed
            if time.monotonic() - last_pub > 0.3:
                last_pub = time.monotonic()
                self._set_base(self.measured_base(), quiet=True,
                               driving=(min(want, real), factor))
            time.sleep(drive.TICK)
        if moved:
            self._settle_base()
            self._set_base(self.measured_base())
        return moved

    def _settle_base(self, longest=3.0):
        """Wait (wall clock) until the base has stopped, but not past a new
        key press: keys are never missed while it settles (version 12; in 11
        this was a fixed wait in simulated time, seconds long on a slow PC)."""
        end = time.monotonic() + longest
        last = self.measured_state()
        while time.monotonic() < end and not self._held_word():
            time.sleep(drive.TICK)
            now = self.measured_state()
            if math.hypot(now.x - last.x, now.y - last.y) < 0.0005 and \
                    abs(now.heading - last.heading) < 0.001:
                return
            last = now

    def _drive_report(self, start, word):
        """How far one hold of a drive key really took the base, by the wall
        clock (version 12): what you saw, not what was asked."""
        if start is None:
            return
        (s0, w0), s1 = start, self.measured_state()
        seconds = max(1e-3, time.monotonic() - w0)
        dist = math.hypot(s1.x - s0.x, s1.y - s0.y)
        turn = math.degrees(route.square_turn(s0.heading, s1.heading))
        self.get_logger().info(
            f'let go after {seconds:.1f} s: the base went {dist * 1000:.0f} mm '
            f'({dist / seconds * 1000:.0f} mm/s real time) and turned {turn:+.0f} deg; '
            f'belts ran {(s1.travel[0] - s0.travel[0]) * 1000:+.0f} / '
            f'{(s1.travel[1] - s0.travel[1]) * 1000:+.0f} mm (left / right)')

    def square_up(self):
        """Turn on the spot to face square to the site (heading 0) before
        building: the arm stands on the chassis, so its angles are measured
        from it (version 12). True once square (or already)."""
        heading, travel = self.measured_drive()
        turn = route.square_turn(heading)
        if abs(turn) < math.radians(0.5):
            return True
        here = self.measured_base()
        log = self.get_logger()
        log.info(f'turning on the spot {math.degrees(turn):+.0f} deg to face square to the site '
                 f'before building (left and right tracks run opposite ways)')
        samples, _ = route.drive_samples([], here, heading, travel, self._base_speed_now(),
                                         end_heading=0.0)
        reason = self._send(self.base_client, to_trajectory(BASE_JOINTS, samples))
        if reason:
            log.error(f'could not turn square: {reason}')
            return False
        self._sleep(1.0)
        self._set_base(self.measured_base())
        return True

    def driven_by_hand(self, todo, waiting):
        """A drive key was pressed while building: finish the brick in hand
        (already done: this runs between bricks), fold the arm and follow the
        keys; carry on building when B (build here) is pressed, or drive to
        the suggested position with N. Returns when it should build again."""
        log = self.get_logger()
        log.info('driving by hand: the arm folds up first (the brick in hand is laid)')
        self.set_gripper(gripper_open())
        self.move_to(*HOME)
        log.info('arm folded: drive with W/S (forward/back) and A/D (turn); B builds from '
                 'where it stands, N drives to the suggested position')
        self._take_flag('build_here')
        self._suggest(todo, waiting, note=False)
        last_note = time.monotonic()
        while rclpy.ok():
            if self._held_word():
                self.drive_by_hand()
                self._suggest(todo, waiting, note=False)
                last_note = time.monotonic()
            # the keys just driven set it again: forget it, or B would come
            # straight back here (v12 fix)
            self._take_flag('drive_wanted')
            goal = self.take_goal()
            if goal is not None and self.drive_base(goal):
                log.info(f'robot moved to ({self.base[0]:.2f}, {self.base[1]:.2f}): carrying on')
                return
            if self._take_flag('build_here'):
                n = self.layable_count(self.base, todo, waiting)
                if n:
                    log.info(f'building from here, {drive.describe(self.measured_state())}: '
                             f'{n} piece(s) can be laid from here')
                    self.square_up()
                    return
                log.warn('nothing left can be laid from here; drive on (the map shows the '
                         'suggested position) or press N to go there')
            self._take_flag('drive_wanted')
            if time.monotonic() - last_note > MOVE_REMINDER:
                last_note = time.monotonic()
                log.info('parked: drive with W/S (forward/back) and A/D (turn), then press B to '
                         'build from here, or N for the suggested position')
            time.sleep(0.05)

    def layable_count(self, p, todo, waiting, poses=None):
        """How many of `todo` could be laid now from the base at p (site
        coordinates): what they rest on is laid, they are in reach and so is
        a brick for each. Counts each brick once."""
        done = set(self.assignments)
        with self._pose_lock:
            world = dict(self.brick_poses) if poses is None else poses
        lay = self.world.shifted(*p)
        free = list(waiting)
        n = 0
        for i in todo:
            if not self.prereq[i] <= done:
                continue
            ws = self.world.slots[i]
            if not stations.reaches(p, ws, self.world.travel_z):
                continue
            if stations._dist_to_rect(p[0], p[1], list(stations.slot_rect(ws))) < BASE_BODY:
                continue                          # the base stands where it goes
            slot = lay.slots[i]
            for b in free:
                if self.tray_mode:
                    # Version 13: the bricks ride along on the tray (or are
                    # loaded onto it there), so any brick that fits will do.
                    if self._fits(b, slot):
                        free.remove(b)
                        n += 1
                        break
                    continue
                pose = world.get(b)
                if pose is None:
                    x, y, z, yaw = self.world.supply_pose(b)
                else:
                    x, y, z, yaw = pose[:4]
                x, y = x - p[0], y - p[1]
                if self._fits(b, slot) and all(layout._reachable(x, y, h, yaw) for h in (
                        z, z + layout.PICK_HOVER, self.world.travel_z)):
                    free.remove(b)
                    n += 1
                    break
        return n

    def suggest_position(self, todo, waiting):
        """(index or None, (x, y), path) of where to build the rest from:
        the first planned position (in the plan's order) from which a piece
        can be laid now and that the base can drive to; if none, the spot on
        the ground grid from which the most can be laid. (None, None, None)
        if nowhere will do."""
        clear = self._keep_clear()
        here = self.measured_base()
        with self._pose_lock:
            poses = dict(self.brick_poses)
        for k, p in enumerate(self.world.stations):
            p = tuple(p)
            if self.layable_count(p, todo, waiting, poses) and clear(*p):
                path = stations.base_path(here, p, clear) if math.dist(here, p) > 0.02 else ()
                if path is not None:
                    return k, p, path
        best = None
        for p in stations.candidates([self.world.slots[i] for i in todo] or self.world.slots):
            if not clear(*p):
                continue
            n = self.layable_count(p, todo, waiting, poses)
            if n and (best is None or (n, -math.dist(here, p)) > best[0]):
                best = ((n, -math.dist(here, p)), p)
        if best is not None:
            path = stations.base_path(here, best[1], clear)
            if path is not None:
                return None, best[1], path
        return None, None, None

    def _suggest(self, todo, waiting, note=True):
        """Show the suggested next position (the window draws it)."""
        k, there, path = self.suggest_position(todo, waiting)
        if there is None:
            return None, None, None
        msg = {'station': (k + 1) if k is not None else 0,
               'stations': len(self.world.stations), 'x': there[0], 'y': there[1],
               'from': list(self.base), 'path': [list(p) for p in path], 'left': len(todo),
               'direction': stations.side_name(self.base, there), 'suggested': True}
        self.move_pub.publish(String(data=json.dumps(msg)))
        if note:
            self.get_logger().info(f'suggested position: ({there[0]:.2f}, {there[1]:.2f})')
        return k, there, path

    def measured_base(self):
        """(x, y) of the base from /joint_states (the slides' positions)."""
        with self._js_lock:
            js = self._joint_state or {}
        return (round(js.get('base_x', self.base[0]), 4), round(js.get('base_y', self.base[1]), 4))

    def measured_drive(self):
        """(heading, (left, right) belt travel m) of the tracked chassis from
        /joint_states."""
        with self._js_lock:
            js = self._joint_state or {}
        return js.get('chassis_yaw', self.heading), tracks.travel_from(js)

    def _set_base(self, xy, quiet=False, driving=None):
        self.base = (round(xy[0], 4), round(xy[1], 4))
        self.heading = self.measured_drive()[0]
        self.layout = self.world.shifted(*self.base)
        self._publish_base(quiet, driving)

    def _publish_base(self, quiet=False, driving=None):
        """Where the base is, for the window; driving = (real mm/s, Gazebo's
        real-time factor) while it is driven by hand (version 12)."""
        deg = math.degrees(math.atan2(math.sin(self.heading), math.cos(self.heading)))
        msg = {'x': self.base[0], 'y': self.base[1], 'heading_deg': round(deg, 1),
               'drive_mm_s': round(self.drive_mm_s), 'rtf': round(self.realtime.factor(), 2)}
        if driving:
            msg['moving_mm_s'] = round(driving[0])
        self.base_pub.publish(String(data=json.dumps(msg)))
        if not quiet:
            self.get_logger().info(f'base at ({self.base[0]:.3f}, {self.base[1]:.3f}), '
                                   f'heading {deg:.0f} deg')

    def _keep_clear(self):
        """What the base must not drive into: the bricks laid so far, the
        pallets and every brick lying in the supply (site coordinates).
        Version 11: where a wall is still to be laid is free ground."""
        w = self.world
        rects = [stations.slot_rect(w.slots[i]) for i in self.assignments]
        rects += [p.corners() for p in w.pallets]
        with self._pose_lock:
            poses = dict(self.brick_poses)
        on_tray = set(self.tray.values())       # version 13: they ride along
        for n, pose in poses.items():
            if n in on_tray or n == self.holding:
                continue
            rects.append(layout.rect_corners(pose[0], pose[1], pose[3], w.piece_length(n),
                                             layout.BRICK_WIDTH))
        return stations.Clearance(rects, stations.BASE_RADIUS + 0.03)

    def wait_for_move(self, todo, waiting, fresh=True):
        """Everything in reach is built: ask for the robot to be moved, wait
        for a move (or make the planned one with auto_move), drive the base
        there and return True to carry on. False if there's nowhere to go."""
        log = self.get_logger()
        k, there, path = self.suggest_position(todo, waiting)
        if there is None:
            left = len(todo)
            log.error(f'{left} piece(s) left that can\'t be laid from anywhere the robot can '
                      f'drive to (what they rest on is not laid, or no brick for them is in '
                      f'reach)')
            return False
        here = self.base
        path = path or (there,)
        name = f'position {k + 1} of {len(self.world.stations)}' if k is not None else \
            'a new position'
        msg = {'station': (k + 1) if k is not None else 0,
               'stations': len(self.world.stations), 'x': there[0],
               'y': there[1], 'from': list(here), 'path': [list(p) for p in path],
               'left': len(todo), 'direction': stations.side_name(here, there)}
        self._take_flag('build_here')
        if fresh:
            # Forget a move sent before this ask, now, before the ask goes
            # out: a move sent after it (even while the arm is still folding
            # up below) is kept and driven.
            with self._goal_lock:
                self.base_goal = None
        log.warn(f'MOVE THE ROBOT: everything it can reach from ({here[0]:.2f}, {here[1]:.2f}) '
                 f'is built; {len(todo)} piece(s) left. Move it {msg["direction"]} to {name} at '
                 f'({there[0]:.2f}, {there[1]:.2f})'
                 + (f' by way of ({path[0][0]:.2f}, {path[0][1]:.2f})' if len(path) > 1 else '')
                 + '; it carries on by itself once it is there. Or drive it anywhere with '
                 'W/S/A/D and press B to build from there.')
        log.warn(f'move it with the GUI\'s robot panel or: ros2 run brick_arm move_base '
                 f'--ros-args -p x:={there[0]} -p y:={there[1]}   (or -p next:=true)')
        self.move_pub.publish(String(data=json.dumps(msg)))
        self.set_gripper(gripper_open())
        self.move_to(*HOME)                       # arm tucked in while the base moves
        last_note = time.monotonic()
        while rclpy.ok():
            with self._goal_lock:
                goal, self.base_goal = self.base_goal, None
            if goal is None and self.auto_move:
                goal = there
                log.info(f'auto_move: driving to {name} by itself')
            if self._held_word():
                self.drive_by_hand()
                last_note = time.monotonic()
            self._take_flag('drive_wanted')
            if self._take_flag('build_here'):
                if any(self._can_lay(i, waiting, self._poses()) for i in todo):
                    self.move_pub.publish(String(data=json.dumps({'station': 0, 'done': True})))
                    log.info(f'building from here, {drive.describe(self.measured_state())}')
                    self.square_up()
                    return True
                log.warn(f'nothing left can be laid from ({self.base[0]:.2f}, '
                         f'{self.base[1]:.2f}); drive on, or press N for ({there[0]:.2f}, '
                         f'{there[1]:.2f})')
            if goal is not None:
                if self.drive_base(goal, path if tuple(goal) == tuple(there) else None):
                    self.move_pub.publish(String(data=json.dumps({'station': 0, 'done': True})))
                    poses = self._poses()
                    if any(self._can_lay(i, waiting, poses) for i in todo):
                        log.info(f'robot moved to ({self.base[0]:.2f}, {self.base[1]:.2f}): '
                                 f'carrying on')
                        return True
                    log.warn(f'nothing left can be laid from ({self.base[0]:.2f}, '
                             f'{self.base[1]:.2f}) either')
                    return self.wait_for_move(todo, waiting, fresh=False)
            if time.monotonic() - last_note > MOVE_REMINDER:
                last_note = time.monotonic()
                log.warn(f'still waiting to be moved to ({there[0]:.2f}, {there[1]:.2f})')
            time.sleep(0.1)
        return False

    def drive_base(self, goal, path=None):
        """Drive the base to `goal` (site coordinates) at the base speed, by
        way of `path` (the plan's waypoints) or a path found clear of the
        structure and the supply. Refuses a goal the slides can't reach or
        that runs into something. True once it is there and settled."""
        log = self.get_logger()
        gx, gy = round(goal[0], 3), round(goal[1], 3)
        lim = stations.BASE_LIMIT + 0.05
        if abs(gx) > lim or abs(gy) > lim:
            log.error(f'move refused: ({gx:.2f}, {gy:.2f}) is outside the work cell: the '
                      f'base must stay within +-{lim:.2f} m, clear of the safety barrier')
            return False
        here = self.measured_base()
        clear = self._keep_clear()
        if not clear(gx, gy):
            log.error(f'move refused: the base would stand on or against the structure or '
                      f'the supply at ({gx:.2f}, {gy:.2f})')
            return False
        if path:
            pts = [here] + [tuple(p) for p in path]
            ok = all(stations.path_clear(a, b, clear) for a, b in zip(pts, pts[1:]))
            if not ok:
                path = None
        if not path:
            path = stations.base_path(here, (gx, gy), clear)
            if path is None:
                log.error(f'move refused: no clear way from ({here[0]:.2f}, {here[1]:.2f}) to '
                          f'({gx:.2f}, {gy:.2f}) round what is laid and the supply')
                return False
            pts = [here] + list(path)
        if not self.base_client.wait_for_server(timeout_sec=5.0):
            log.error('the base controller is not running: move it in Gazebo is not possible')
            return False
        heading, travel = self.measured_drive()
        speed = self._base_speed_now()
        samples, _ = route.drive_samples(pts[1:], pts[0], heading, travel, speed,
                                         end_heading=0.0)
        if not samples:
            self._set_base(self.measured_base())
            return True
        seconds = samples[-1][0]
        turns = sum(1 for p in route.drive_plan(pts[1:], pts[0], heading, speed,
                                                end_heading=0.0)[0] if p[0] == 'turn')
        log.info(f'driving the base on its tracks from ({here[0]:.2f}, {here[1]:.2f}) to '
                 f'({gx:.2f}, {gy:.2f}) at {self.speed.base_mm_s:g} mm/s, turning on the spot '
                 f'{turns} time{"s" if turns != 1 else ""} (the last to face square to the '
                 f'site), about {seconds:.0f} s of simulated time')
        reason = self._send(self.base_client, to_trajectory(BASE_JOINTS, samples))
        if reason:
            log.error(f'base move failed: {reason}')
            self._set_base(self.measured_base())
            return False
        self._sleep(BASE_SETTLE)
        self._set_base(self.measured_base())
        off = math.dist(self.base, (gx, gy))
        if off > 0.02:
            log.warn(f'the base stopped {off * 1000:.0f} mm from where it was sent')
        return True

    def run(self):
        log = self.get_logger()
        self.release_all_bricks()

        log.info('waiting for controllers ...')
        for client in (self.arm, self.gripper):
            while not client.wait_for_server(timeout_sec=2.0):
                if not rclpy.ok():
                    return
                log.info(f'still waiting for {client._action_name}')
        if not self.inspector.wait_for_service(timeout_sec=10.0):
            log.warn('wall_inspector is not running: bricks will not be checked')

        # Release everything once more now that the controllers are up,
        # before the arm makes its first move.
        self.release_all_bricks()
        self._sleep(1.0)
        if self.tray_mode and not self.load_start_tray():   # version 13: bricks on the robot
            return

        lay = self.layout
        log.info(layout.describe(lay))
        log.info(f'brick: {layout.BRICK.label()}')
        log.info(f'speeds: joints {self.speed.joint_rpm:g} rpm ({self.speed.joint:.3f} rad/s), '
                 f'gripper in straight lines {self.speed.linear_mm_s:g} mm/s, '
                 f'base {self.speed.base_mm_s:g} mm/s')
        try:
            quick, plain = route.estimate(lay, self.speed), route.estimate(lay, self.speed, False)
            log.info(f'route plan: about {quick:.0f} s of arm motion (bricks fetched quickest '
                     f'first, the nearer wrist turn, the lowest clear height for every swing); '
                     f'{plain:.0f} s in number order at the fixed {lay.travel_z:.2f} m '
                     f'travel height')
        except (kinematics.UnreachableError, IndexError, ValueError) as exc:
            log.warn(f'route estimate not available: {exc}')
        log.info('moving to the home pose')
        self.set_gripper(gripper_open())
        self.move_to(*HOME)
        if not self.arm_is_free():
            return
        self._publish_assignments()

        start = self.get_clock().now()
        waiting = list(range(1, lay.supply_count + 1))   # bricks not used yet
        stopped = False
        first = self.start_slot - 1 if 0 < self.start_slot <= lay.count else None
        if self.start_slot and first is None:
            log.warn(f'start_slot {self.start_slot} is not a slot of this plan (1-{lay.count}): '
                     f'the robot chooses where to start')
        todo = layout.start_order(self.world, first)
        if first is not None:
            ws = self.world.slots[first]
            log.info(f'starting brick (chosen): slot {first + 1}, course {ws.course + 1}, at '
                     f'({ws.x:.2f}, {ws.y:.2f}); it is laid first, then each course goes on '
                     f'from there')
        else:
            log.info('starting brick: the robot chooses (automatic start)')
        if len(self.world.stations) > 1:
            log.info(f'this structure is built from {len(self.world.stations)} robot positions: '
                     + ', '.join(f'{k + 1} at ({x:.2f}, {y:.2f}) for '
                                 f'{self.world.slot_station.count(k)} pieces'
                                 for k, (x, y) in enumerate(self.world.stations)))
        self._set_base(self.measured_base())
        while todo:
            if self._take_flag('drive_wanted'):   # a drive key (v11): fold, then follow it
                self.driven_by_hand(todo, waiting)
                continue
            goal = self.take_goal()          # a move asked for while building
            if goal is not None:
                self.manual_move(goal)
                continue                     # newer moves first, then build on
            if abs(route.square_turn(self.measured_drive()[0])) > math.radians(0.5):
                self.square_up()             # the arm's angles are from the chassis
            poses = self._poses()
            # A chosen starting brick goes first: until it is laid, nothing
            # else is laid, and the robot is asked to move to where it reaches it.
            pending = [first] if first in todo else todo
            i = next((i for i in pending if self._can_lay(i, waiting, poses)), None)
            if i is None:
                if not self.wait_for_move(pending, waiting):
                    stopped = True
                    break
                continue
            if self.tray_mode and not self.tray_has_brick_for(i):
                # Version 13: nothing on the tray for it: stop and have it loaded.
                if not self.load_tray([i] + [j for j in todo if j != i], waiting):
                    stopped = True
                    break
                continue
            todo.remove(i)
            lay = self.layout                # seen from where the base stands now
            slot = lay.slots[i]
            ws = self.world.slots[i]
            label = (f'[{lay.count - len(todo)}/{lay.count}] slot {i + 1}, course '
                     f'{slot.course + 1}, piece {slot.column + 1} ({ws.x:.3f}, {ws.y:.3f}, '
                     f'{ws.z:.4f})')
            try:
                n = self.pick_for_slot(i, waiting, label)
                if n is None:
                    log.error(f'{label}: no usable brick left; stopping')
                    stopped = True
                    break
                test = self.fault_test if i + 1 == self.fault_slot else ''
                if test == 'drop':
                    log.warn(f'{label}: fault test - putting brick {n} on the ground '
                             f'instead of in its slot')
                    self.put_down_elsewhere(n)
                    self.assignments[i] = n
                elif test == 'shift':
                    log.warn(f'{label}: fault test - laying brick {n} out of line')
                    self.place_in_slot(i, n, shift=FAULT_SHIFT)
                else:
                    log.info(f'{label}: laying brick {n}')
                    self.place_in_slot(i, n)
                got = self.brick_pose(n, timeout=2.0, fresh=True)
                if got is not None and test != 'drop':
                    off = math.dist(got[:3], (slot.x, slot.y, slot.z)) * 1000
                    turn = math.degrees(layout.heading_gap(got[3], slot.yaw,
                                                           layout.turn_period(slot.length)))
                    log.info(f'[{lay.count - len(todo)}/{lay.count}] slot {i + 1}: brick {n} '
                             f'placed {off:.1f} mm and {turn:.1f} deg from its slot')
                # Check every brick laid so far (this one included) before
                # building on: a fault is easiest to fix before it's covered.
                self.repair(waiting, slot.course + 1, f'check after slot {i + 1}')
            except RepairStop as exc:
                self._stop_for_attention(str(exc))
                return
            except Exception as exc:
                raise RuntimeError(f'slot {i + 1}: {exc}') from exc

        try:
            left = 0 if stopped else self.repair(waiting, lay.rows, 'final check')
        except RepairStop as exc:
            self._stop_for_attention(str(exc))
            return
        lay = self.layout
        placed = len(self.assignments)
        if placed < lay.count:
            log.error(f'{placed}/{lay.count} pieces laid: {lay.count - placed} NOT laid'
                      + (f', {left} out of place' if left else '') + '; returning home')
        else:
            log.info(f'{placed}/{lay.count} pieces laid'
                     + (f', {left} still out of place' if left else ', all in place')
                     + '; returning home')
        self.move_to(*HOME)
        elapsed = (self.get_clock().now() - start).nanoseconds * 1e-9
        log.info(f'structure {"finished" if placed == lay.count else "stopped"} in '
                 f'{elapsed:.0f} s of simulation time')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = BrickPlacer()
    except layout.LayoutError as exc:
        get_logger('brick_place').error(f'cannot build this wall: {exc}')
        rclpy.shutdown()
        raise SystemExit(1)
    # One thread runs every callback (they only store a pose or finish a
    # future); the task itself runs in the main thread. A single-threaded
    # executor needs far less CPU per message than a multi-threaded one, which
    # matters with 80 bricks' poses coming in.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # report and exit cleanly
        node.get_logger().error(f'task stopped: {exc}')
    finally:
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
