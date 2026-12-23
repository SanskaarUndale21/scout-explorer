"""Record the run for scoring: true and estimated path, coverage over time, map snapshots. Writes one .npz file."""
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class Recorder(Node):
    def __init__(self):
        super().__init__("recorder")
        self.out = self.declare_parameter("output", "run.npz").value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        self.create_subscription(String, "exploration_status", self.on_status, latched)
        self.create_subscription(Odometry, "ground_truth", self.on_truth, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.truth = self.odom = self.t0 = self.end = None
        self.rows, self.maps, self.state = [], [], "waiting"
        self.create_timer(0.5, self.sample)
        self.create_timer(20.0, self.save)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def flat(p):
        q = p.orientation
        return p.position.x, p.position.y, np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def on_truth(self, m):
        self.truth = self.flat(m.pose.pose)

    def on_odom(self, m):
        self.odom = self.flat(m.pose.pose)

    def on_status(self, m):
        self.get_logger().info(f"status: {m.data}")
        self.state = m.data
        if self.t0 is None:
            self.t0 = self.now()
        if m.data.startswith("done"):
            self.end = self.now()
            self.sample()
            self.save()

    def on_map(self, m):
        g = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        o = m.info.origin.position
        t = self.now()
        self.last = (t, g, o.x, o.y, m.info.resolution)
        if not self.maps or t - self.maps[-1][0] > 4:
            self.maps.append(self.last)

    def sample(self):
        if self.t0 is None or self.truth is None or self.odom is None:
            return
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        except TransformException:
            return
        yaw = np.arctan2(2 * (t.rotation.w * t.rotation.z), 1 - 2 * t.rotation.z ** 2)
        self.rows.append((self.now() - self.t0, *self.truth, t.translation.x, t.translation.y, yaw, *self.odom,
                          float(np.count_nonzero(self.last[1] == 0)) * self.last[4] ** 2 if self.maps else 0.0))

    def save(self):
        if not self.rows:
            return
        snaps = self.maps + ([self.last] if self.maps and self.last[0] != self.maps[-1][0] else [])
        data = dict(path=np.array(self.rows), status=self.state, resolution=snaps[-1][4],
                    map_times=np.array([s[0] - self.t0 for s in snaps]), map_origins=np.array([s[2:4] for s in snaps]))
        data.update({f"map{i}": s[1] for i, s in enumerate(snaps)})
        part = self.out + ".part.npz"
        np.savez_compressed(part, **data)
        os.replace(part, self.out)                    # never leave a half-written file


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
