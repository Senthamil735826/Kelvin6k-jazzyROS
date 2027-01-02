"""Move the robot's wheeled base: the manual move the robot asks for.

When the robot has built everything it can reach it stops, says
"MOVE THE ROBOT ..." and waits. This command tells it where to go; brick_place
checks the way is clear (no driving into the structure or the supply), drives
the base there at the base speed (200-500 mm/s) and carries on building by itself.

  ros2 run brick_arm move_base --ros-args -p next:=true
        go to the position the robot asked for
  ros2 run brick_arm move_base --ros-args -p x:=1.5 -p y:=2.0
        go to a place on the site (m)
  ros2 run brick_arm move_base --ros-args -p dx:=0.25
        jog: move by this much from where it is (m)
  ros2 run brick_arm move_base --ros-args -p serve:=true
        version 10.3: keep running and send a move for every line read
        on standard input, at once: "goal X Y" (m, site) or "next". The
        window starts one of these with the build, so a key press or a
        button reaches the robot in milliseconds instead of the seconds a
        new `ros2 run` takes to start. Version 11 adds "drive WORD" (WORD:
        forward, back, left, right or stop; sent again and again while a
        key is held, see drive.py) and "build" (build from where it stands).

Topics: reads /robot/move_request and /robot/base_position (brick_place,
latched); publishes geometry_msgs/Point on /robot/base_goal.
"""

import json
import math
import queue
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from brick_arm import drive

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def goal_from(request, position, x=None, y=None, dx=0.0, dy=0.0, use_next=False):
    """(x, y) to send, or (None, reason). request / position: the latest
    /robot/move_request and /robot/base_position (dicts) or None."""
    if use_next:
        if not request or not request.get('station'):
            return None, 'the robot has not asked to be moved'
        return (float(request['x']), float(request['y'])), None
    if x is not None and y is not None:
        return (float(x), float(y)), None
    if dx or dy:
        if not position:
            return None, 'the base position is not known yet (is brick_place running?)'
        return (round(position['x'] + dx, 4), round(position['y'] + dy, 4)), None
    return None, 'give next:=true, or x and y, or dx / dy'


def parse_serve_line(line, request):
    """(x, y) for one line of serve mode, or (None, reason). Version 11:
    "drive WORD" and "build" give ('drive', WORD) (drive.py); version 12:
    "drive speed N" gives ('drive', 'speed N')."""
    words = line.split()
    if not words:
        return None, 'empty line'
    if words[0] == 'build' and len(words) == 1:
        return ('drive', 'build'), None
    if words[0] == 'drive' and len(words) == 2 and words[1] in drive.WORDS:
        return ('drive', words[1]), None
    if words[0] == 'drive' and len(words) == 3 and words[1] == 'speed':     # version 12
        word, value = drive.parse(' '.join(words[1:]))
        if word == 'speed':
            return ('drive', f'speed {value:g}'), None
    if words[0] == 'next':
        return goal_from(request, None, use_next=True)
    if words[0] == 'goal' and len(words) == 3:
        try:
            return (round(float(words[1]), 4), round(float(words[2]), 4)), None
        except ValueError:
            pass
    return None, f'"{line.strip()}" is not "goal X Y", "next", "drive WORD" or "build"'


class MoveBase(Node):

    def __init__(self):
        super().__init__('move_base')
        any_type = ParameterDescriptor(dynamic_typing=True)
        self.use_next = bool(self.declare_parameter('next', False, any_type).value)
        x = self.declare_parameter('x', float('nan'), any_type).value
        y = self.declare_parameter('y', float('nan'), any_type).value
        self.x = None if x is None or math.isnan(float(x)) else float(x)
        self.y = None if y is None or math.isnan(float(y)) else float(y)
        self.dx = float(self.declare_parameter('dx', 0.0, any_type).value)
        self.dy = float(self.declare_parameter('dy', 0.0, any_type).value)
        self.serve = bool(self.declare_parameter('serve', False, any_type).value)
        self.request = None
        self.position = None
        self.create_subscription(String, '/robot/move_request', self._on_request, LATCHED)
        self.create_subscription(String, '/robot/base_position', self._on_position, LATCHED)
        self.pub = self.create_publisher(Point, '/robot/base_goal', 10)
        self.drive_pub = self.create_publisher(String, drive.DRIVE_TOPIC, 20)

    def _on_request(self, msg):
        self.request = json.loads(msg.data)

    def _on_position(self, msg):
        self.position = json.loads(msg.data)

    def serve_lines(self, stream):
        """Version 10.3: send a move for every line of `stream` until it
        closes: "goal X Y" or "next". Returns 0."""
        log = self.get_logger()
        lines = queue.Queue()

        def read():
            for line in stream:
                lines.put(line)
            lines.put(None)
        threading.Thread(target=read, daemon=True).start()
        log.info('ready: one move per line ("goal X Y" or "next")')
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            try:
                line = lines.get_nowait()
            except queue.Empty:
                continue
            if line is None:
                return 0
            goal, reason = parse_serve_line(line, self.request)
            if goal is None:
                log.error(f'nothing sent: {reason}')
                continue
            if goal[0] == 'drive':
                self.drive_pub.publish(String(data=goal[1]))
                if goal[1] not in drive.MOTION:      # not every heartbeat
                    log.info(f'sent: {goal[1]}')
                continue
            self.pub.publish(Point(x=goal[0], y=goal[1], z=0.0))
            log.info(f'move sent: ({goal[0]:.2f}, {goal[1]:.2f})')
        return 0

    def run(self):
        log = self.get_logger()
        if self.serve:
            return self.serve_lines(sys.stdin)
        needs_info = self.use_next or (self.x is None and (self.dx or self.dy))
        deadline = time.monotonic() + (5.0 if needs_info else 0.5)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.use_next and self.request:
                break
            if not self.use_next and self.position and needs_info:
                break
        goal, reason = goal_from(self.request, self.position, self.x, self.y, self.dx,
                                 self.dy, self.use_next)
        if goal is None:
            log.error(f'nothing sent: {reason}')
            return 1
        # Wait for brick_place to be subscribed, then send a few times.
        for _ in range(50):
            if self.pub.get_subscription_count():
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        for _ in range(3):
            self.pub.publish(Point(x=goal[0], y=goal[1], z=0.0))
            rclpy.spin_once(self, timeout_sec=0.1)
        log.info(f'asked the robot to move its base to ({goal[0]:.2f}, {goal[1]:.2f}); it '
                 f'checks the way is clear, drives there and carries on building')
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = MoveBase()
    try:
        code = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
