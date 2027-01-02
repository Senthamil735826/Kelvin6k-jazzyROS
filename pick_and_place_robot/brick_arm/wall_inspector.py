"""wall_inspector: checks every laid brick against its slot.

It plans the same structure as brick_place (same parameters), listens to
the real pose of every brick from Gazebo, and to /wall/assignments, where
brick_place says which brick went into which slot. For each laid slot it
decides:

  ok         the brick sits in its slot (within POSITION_TOL and TURN_TOL)
  misplaced  the brick is near its slot but shifted or turned too much
  missing    the brick is not in its slot any more (fell off, knocked away,
             or never arrived)
  tipped     the brick is lying on its side or end

Interfaces:
  /wall/inspect      std_srvs/Trigger. success = no faults; message = JSON
                     {"laid": n, "ok": n, "faults": [ {...}, ... ]} where each
                     fault has slot, brick, kind, course, offset_mm, turn_deg
                     and pose [x, y, z, yaw, up].
  /wall/status       std_msgs/String, the same JSON once a second.
  /wall/assignments  std_msgs/String (subscribed, latched): JSON
                     {"<slot index>": <brick number>, ...} (slot index 0-based).

brick_place calls /wall/inspect after each brick, after each course and at
the end, and re-picks and re-places every brick that is reported.
"""

import json
import math
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

from brick_arm import layout, params
from brick_arm.inspection import inspect

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class WallInspector(Node):

    def __init__(self):
        super().__init__('wall_inspector')
        self.layout = params.plan_from_node(self)
        self._lock = threading.Lock()
        self.poses = {}
        self.assignments = {}
        self._last_summary = None
        for n in range(1, self.layout.supply_count + 1):
            self.create_subscription(PoseStamped, f'/model/brick_{n}/pose',
                                     lambda msg, n=n: self._on_pose(n, msg), 10)
        self.create_subscription(String, '/wall/assignments', self._on_assignments, LATCHED)
        self.status_pub = self.create_publisher(String, '/wall/status', 10)
        self.create_service(Trigger, '/wall/inspect', self._on_inspect)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(f'inspecting: {layout.describe(self.layout)}')

    def _on_pose(self, n, msg):
        t, r = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y * r.y + r.z * r.z))
        up = 1 - 2 * (r.x * r.x + r.y * r.y)   # 1.0 = lying flat
        with self._lock:
            self.poses[n] = (t.x, t.y, t.z, yaw, up)

    def _on_assignments(self, msg):
        try:
            data = {int(k): int(v) for k, v in json.loads(msg.data).items()}
        except (ValueError, AttributeError):
            self.get_logger().warn(f'bad /wall/assignments message: {msg.data!r}')
            return
        with self._lock:
            self.assignments = data

    def report(self):
        with self._lock:
            return inspect(self.layout, dict(self.assignments), dict(self.poses))

    def _on_inspect(self, request, response):
        rep = self.report()
        response.success = not rep['faults']
        response.message = json.dumps(rep)
        return response

    def _publish_status(self):
        rep = self.report()
        self.status_pub.publish(String(data=json.dumps(rep)))
        summary = (rep['laid'], rep['ok'],
                   tuple((f['slot'], f['kind']) for f in rep['faults']))
        if summary != self._last_summary:
            self._last_summary = summary
            text = f"{rep['ok']}/{rep['laid']} laid bricks in place"
            if rep['faults']:
                text += '; ' + ', '.join(
                    f"slot {f['slot'] + 1} (brick {f['brick']}) {f['kind']}"
                    + (f" {f['offset_mm']} mm / {f['turn_deg']} deg off"
                       if f['offset_mm'] is not None else '')
                    for f in rep['faults'])
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = WallInspector()
    except layout.LayoutError as exc:
        get_logger('wall_inspector').error(f'cannot build this structure: {exc}')
        rclpy.shutdown()
        raise SystemExit(1)
    executor = SingleThreadedExecutor()    # short callbacks: the cheapest executor
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:          # Ctrl+C can tear the context down mid-wait
        if rclpy.ok():
            raise
    finally:
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
