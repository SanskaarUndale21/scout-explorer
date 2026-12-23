"""Drive the robot: pick a frontier, send it to Nav2, look again, repeat until nothing is left, then go home."""
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .frontier import choose, find_frontiers

PERIOD = 1.0            # seconds between decisions
CLEARANCE = 0.27        # metres from robot centre to obstacles (robot radius 0.20 plus margin)
MIN_FRONTIER = 0.35     # metres; shorter gaps are noise
STUCK_TIME = 12.0       # give up on a goal after this long without progress
TOO_CLOSE = 0.5         # metres; a goal this near reveals nothing that a turn on the spot would not
DONE_AFTER = 4          # decisions in a row without a frontier before declaring victory


class Explorer(Node):
    def __init__(self):
        super().__init__("explorer")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        self.status = self.create_publisher(String, "exploration_status", latched)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.spin = ActionClient(self, Spin, "spin")
        self.spun_at = None                 # where the robot last looked around
        self.map = self.active = self.goal = None
        self.failed = []                    # map-frame positions of goals that did not work out
        self.best = float("inf")
        self.moved_at = self.now()
        self.home = None
        self.empty = self.sent = 0
        self.going_home = self.finished = self.waiting = False
        self.create_timer(PERIOD, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        self.map = msg

    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform.translation
            return t.x, t.y
        except TransformException:
            return None

    def step(self):
        at = self.pose()
        if self.finished or self.map is None or at is None or not (self.nav.server_is_ready() and self.spin.server_is_ready()):
            return
        if self.home is None:
            self.home = at
            self.status.publish(String(data="exploring"))
            self.look_around(at)            # the mapper needs movement before it shows anything
        if self.waiting:
            return
        if self.goal is not None:
            left = float(np.hypot(self.goal[0] - at[0], self.goal[1] - at[1]))
            if left < self.best - 0.1:
                self.best, self.moved_at = left, self.now()
            if self.now() - self.moved_at > STUCK_TIME:
                self.get_logger().warn("no progress, trying somewhere else")
                self.failed.append(self.goal)
                self.cancel()
                return
        if self.going_home:
            if self.goal is None:
                self.finish()
            return

        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y

        def cell(p):
            return int((p[1] - oy) / res), int((p[0] - ox) / res)

        found = find_frontiers(grid, cell(at), CLEARANCE / res, int(MIN_FRONTIER / res),
                               avoid=[cell(p) for p in self.failed], avoid_radius=0.4 / res, reach=0.8 / res)
        far = [f for f in found if f.distance * res > TOO_CLOSE]
        if found and not far and self.goal is None and self.look_around(at):
            return
        found = far
        if not found:
            self.empty += 1
            if self.empty >= DONE_AFTER and self.goal is None:
                self.get_logger().info(f"nothing left to explore after {self.sent} goals, going home")
                self.status.publish(String(data="returning"))
                self.going_home = True
                self.send(self.home)
            return
        self.empty = 0
        # keep driving while the current goal still leads to something unknown
        if self.goal is not None:
            g = cell(self.goal)
            if any((f.centre[0] - g[0]) ** 2 + (f.centre[1] - g[1]) ** 2 < (1.0 / res) ** 2 for f in found):
                return
        f = choose(found)
        self.get_logger().info(f"{len(found)} frontiers, going to one {f.distance * res:.1f} m away, {f.size * res:.1f} m long")
        self.send((ox + (f.goal[1] + 0.5) * res, oy + (f.goal[0] + 0.5) * res))

    def look_around(self, at):
        """Turn once on the spot. Returns False if that was already done here."""
        if self.spun_at is not None and np.hypot(at[0] - self.spun_at[0], at[1] - self.spun_at[1]) < 0.4:
            return False
        if not self.spin.server_is_ready():
            return False
        self.spun_at, self.waiting = at, True

        def release(_):
            self.waiting = False

        def accepted(future):
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(release)
            else:
                self.waiting = False

        goal = Spin.Goal()
        goal.target_yaw = 6.28
        goal.time_allowance.sec = 15
        self.spin.send_goal_async(goal).add_done_callback(accepted)
        return True

    def send(self, xy):
        self.waiting = True
        self.sent += 1
        self.goal, self.best, self.moved_at = xy, float("inf"), self.now()
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(xy[0]), float(xy[1])
        msg.pose.pose.orientation.w = 1.0
        self.nav.send_goal_async(msg).add_done_callback(lambda f, xy=xy: self.on_accept(f, xy))

    def on_accept(self, future, xy):
        self.waiting = False
        handle = future.result()
        if not handle.accepted:
            self.failed.append(xy)
            self.goal = None
            return
        self.active = handle
        handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(f, h))

    def on_result(self, future, handle):
        if handle is not self.active:
            return                          # an older goal that has been replaced
        if future.result().status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn("goal could not be reached")
            if not self.going_home:
                self.failed.append(self.goal)
        self.goal = self.active = None

    def cancel(self):
        if self.active is not None:
            self.active.cancel_goal_async()
        self.goal = self.active = None

    def finish(self):
        self.finished = True
        at = self.pose()
        off = float(np.hypot(at[0] - self.home[0], at[1] - self.home[1]))
        self.get_logger().info(f"done: {self.sent} goals, {len(self.failed)} abandoned, {off:.2f} m from start")
        self.status.publish(String(data=f"done {self.sent} {len(self.failed)} {off:.3f}"))


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        time.sleep(0.1)


if __name__ == "__main__":
    main()
