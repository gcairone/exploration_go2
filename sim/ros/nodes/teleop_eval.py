#!/usr/bin/env python3
"""Scripted 'human' teleoperation on /cmd_vel (steers by the ground-truth pose, like an operator looking at the robot)
while recording ground truth, FAST-LIO /Odometry and /cloud_registered to an .npz for evaluation.
usage: teleop_eval.py OUT.npz [route=maze_loop|corridor|path/to/route.json]   (json: {"waypoints": [[x, y], ...]} in world coordinates)"""
import sys, time, json
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

ROUTES = {   # world coordinates of the default maze (share/maze_creator/maze.txt)
    "maze_loop": [(3.75, -3.75), (3.75, -1.2), (3.75, -3.75), (5.2, -3.75), (0.8, -3.75), (3.0, -3.75)],
    "corridor": [(5.2, -3.75), (0.8, -3.75), (3.0, -3.75)],
}


def yaw_of(q):  # q = (w, x, y, z)
    w, x, y, z = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Teleop(Node):
    def __init__(self, out, route):
        super().__init__("teleop_eval", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.out, self.i = out, 0
        self.wps = [tuple(w) for w in json.load(open(route))["waypoints"]] if route.endswith(".json") else ROUTES[route]; self.wp_t = []
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.gt, self.est, self.cloud = [], [], []
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 20)
        self.create_subscription(Odometry, "/Odometry", self.on_est, 50)
        self.create_subscription(PointCloud2, "/cloud_registered", self.on_cloud, 5)
        self.grid = None
        self.create_subscription(OccupancyGrid, '/projected_map', self.on_grid, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.ncloud = 0; self.done_t = None; self.finished = False
        self.create_timer(0.1, self.tick)
        self.last = None

    @staticmethod
    def rec(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        return [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, q.w, q.x, q.y, q.z]

    def on_grid(self, m): self.grid = m

    def on_gt(self, m): self.gt.append(self.rec(m)); self.last = self.gt[-1]
    def on_est(self, m): self.est.append(self.rec(m))

    def on_cloud(self, m):
        self.ncloud += 1
        if self.ncloud % 4: return
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
        self.cloud.append(np.unique(np.round(a / 0.05).astype(np.int32), axis=0))   # 5 cm voxels

    def tick(self):
        cmd = Twist()
        if self.last is not None and self.i < len(self.wps):
            t, x, y, _, *q = self.last; yaw = yaw_of(q)
            dx, dy = self.wps[self.i][0] - x, self.wps[self.i][1] - y; dist = np.hypot(dx, dy)
            err = (np.arctan2(dy, dx) - yaw + np.pi) % (2 * np.pi) - np.pi
            if dist < 0.15: self.i += 1; self.wp_t.append(t); self.get_logger().info(f"waypoint {self.i}/{len(self.wps)} reached at t={t:.1f}")
            else:
                cmd.angular.z = float(np.clip(1.2 * err, -0.6, 0.6))
                cmd.linear.x = 0.3 if abs(err) < 0.25 else 0.0
        elif self.i >= len(self.wps) and not self.finished:
            self.done_t = self.done_t or time.time()
            if time.time() - self.done_t > 3: self.finish()
        self.pub.publish(cmd)

    def finish(self):
        self.finished = True
        np.savez_compressed(self.out, wp_t=np.array(self.wp_t), gt=np.array(self.gt), est=np.array(self.est),
                            cloud=np.concatenate(self.cloud) if self.cloud else np.zeros((0, 3), np.int32),
                            **({} if self.grid is None else dict(grid=np.array(self.grid.data, np.int8), grid_info=np.array([self.grid.info.resolution, self.grid.info.width, self.grid.info.height, self.grid.info.origin.position.x, self.grid.info.origin.position.y]))))
        self.get_logger().info(f"saved {self.out}: gt {len(self.gt)}, est {len(self.est)}, cloud chunks {len(self.cloud)}")
        raise SystemExit


def main():
    rclpy.init(); n = Teleop(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "maze_loop")
    try: rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt): pass


if __name__ == "__main__":
    main()
