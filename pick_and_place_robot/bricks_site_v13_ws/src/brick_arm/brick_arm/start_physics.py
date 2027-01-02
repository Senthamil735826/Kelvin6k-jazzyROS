"""Release every brick lock, then start the physics.

Gazebo's DetachableJoint system locks its brick to the gripper as soon as the
robot appears; there is no option to start unlocked. sim.launch.py therefore
starts Gazebo paused and runs this node once the robot is spawned:

  1. it sends /brick_N/detach for every brick (through the ROS-Gazebo bridge)
     for a few seconds of wall-clock time, so each lock is made and removed
     before a single physics step runs;
  2. it un-pauses the world (gz service /world/<world>/control);
  3. it waits until the simulation clock moves;
  4. version 11: it keeps sending detach for `after_time` seconds more, then
     exits. With the wrist camera Gazebo loads its renderer at start-up and
     can be busy for a few seconds just then; a lock it makes only after
     that was never released, and the arm stayed joined to a brick held
     still (it could not move at all). The arm touches no brick yet, so a
     late release harms nothing.

Only then do the controllers, wall_inspector and brick_place start. Without
this, the locked bricks were pulled about during the first seconds; with the
PGS contact solver a pallet column pulled that way kept creeping and tipped
over during the build.

Parameters:
  brick_count   number of bricks (brick_1 .. brick_N)
  world         Gazebo world name (default 'site')
  release_time  seconds of wall-clock time to keep sending detach (default 3.0)
  after_time    seconds to keep sending it after the physics started (default 2.0)
  tray          version 13: also release every brick's tray lock (default false)
  tray_keep     version 13: bricks whose tray lock is kept ("12,11,..."): the
                ones that start on the tray
"""
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty

UNPAUSE_TRIES = 5


def unpause_command(world):
    return ['gz', 'service', '-s', f'/world/{world}/control',
            '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', 'pause: false']


class StartPhysics(Node):
    def __init__(self):
        super().__init__('start_physics')
        self.count = int(self.declare_parameter('brick_count', 0).value)
        self.world = str(self.declare_parameter('world', 'site').value)
        self.release_time = float(self.declare_parameter('release_time', 3.0).value)
        self.after_time = float(self.declare_parameter('after_time', 2.0).value)
        # Version 13: with the bricks on the robot (supply 'tray') every brick
        # also has a lock to the tray, made at start-up too: release those,
        # except on the bricks that start on the tray (tray_keep): their
        # tray lock, made with the brick on its tray spot, is what holds them.
        self.tray = bool(self.declare_parameter('tray', False).value)
        keep = str(self.declare_parameter('tray_keep', '').value)
        self.keep = {int(v) for v in keep.replace(',', ' ').split()}
        topics = [f'/brick_{n}/detach' for n in range(1, self.count + 1)]
        if self.tray:
            topics += [f'/brick_{n}/tray_detach' for n in range(1, self.count + 1)
                       if n not in self.keep]
        self.pubs = [self.create_publisher(Empty, t, 10) for t in topics]
        self.clock = None
        self.create_subscription(Clock, '/clock', self._on_clock, 10)

    def _on_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def release(self):
        log = self.get_logger()
        end = time.monotonic() + 15.0
        while time.monotonic() < end and not all(p.get_subscription_count() for p in self.pubs):
            self._spin_for(0.2)
        if not all(p.get_subscription_count() for p in self.pubs):
            log.warn('the lock bridge is not up yet; sending detach anyway')
        self._send_detach(self.release_time)
        log.info(f'released the locks on all {self.count} bricks before the physics started')

    def _send_detach(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for p in self.pubs:
                p.publish(Empty())
            self._spin_for(0.2)

    def release_again(self):
        """Keep releasing for a moment after the physics started (a lock
        Gazebo made late, while it was busy loading, is released too)."""
        self._send_detach(self.after_time)
        self.get_logger().info(f'kept the brick locks released for {self.after_time:g} s '
                               f'after the physics started')

    def unpause(self):
        log = self.get_logger()
        for attempt in range(1, UNPAUSE_TRIES + 1):
            try:
                out = subprocess.run(unpause_command(self.world), capture_output=True,
                                     text=True, timeout=15)
                ok = out.returncode == 0 and 'true' in out.stdout
            except (OSError, subprocess.TimeoutExpired) as exc:
                ok, out = False, exc
            start = self.clock
            self._spin_for(1.0)
            if ok and self.clock is not None and (start is None or self.clock > start):
                log.info('physics started')
                return True
            log.warn(f'could not start the physics yet (try {attempt}/{UNPAUSE_TRIES}): '
                     f'{getattr(out, "stderr", out) or "the clock did not move"}')
        log.error(f'could not un-pause Gazebo world {self.world}: press the play button '
                  f'in the Gazebo window, or run: {" ".join(unpause_command(self.world))}')
        return False


def main():
    rclpy.init()
    node = StartPhysics()
    try:
        node.release()
        ok = node.unpause()
        if ok:
            node.release_again()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
