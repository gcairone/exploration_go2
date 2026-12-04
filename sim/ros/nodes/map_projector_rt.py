#!/usr/bin/env python3
"""3D -> 2D occupancy projection with ray-traced free space (log-odds), for a lidar that does NOT see the floor nearby.

Input : /cloud_registered (world-frame points, FAST-LIO) + /Odometry (sensor pose at the same time).
Per scan, in the horizontal plane:
  * points whose height above the ground is in [obs_min, obs_max]  -> occupied evidence at their cell, and every cell
    crossed by the ray sensor->point is free evidence (once per cell per scan);
  * points below obs_min (floor hits)                               -> the ray to them is free evidence only;
  * points above obs_max (ceiling, overhangs)                        -> ignored.
Ground height = (low-passed sensor z) - sensor_height, so the band follows the SLAM z drift and the gait bounce.
Output: /projected_map (OccupancyGrid, transient_local, frame map): unknown(-1) / free(0) / occupied(100).
"""
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2


class Projector(Node):
    def __init__(self):
        super().__init__("map_projector_rt")
        P = self.declare_parameter
        self.res = float(P("resolution", 0.1).value); w = float(P("width", 40.0).value); h = float(P("height", 40.0).value)
        self.sensor_h = float(P("sensor_height", 0.40).value)          # sensor above the ground (m)
        self.omin = float(P("obstacle_min", 0.15).value); self.omax = float(P("obstacle_max", 0.9).value)   # above ground
        self.max_range = float(P("max_range", 12.0).value)
        self.l_occ, self.l_free = float(P("l_occ", 0.85).value), float(P("l_free", -0.4).value)
        self.lclamp = float(P("clamp", 4.0).value); self.occ_keep = float(P("occupied_free_scale", 0.25).value); self.t_occ, self.t_free = float(P("thr_occ", 0.6).value), float(P("thr_free", -0.4).value)
        self.W, self.H = int(round(w / self.res)), int(round(h / self.res)); self.ox, self.oy = -w / 2, -h / 2
        self.L = np.zeros((self.H, self.W), np.float32); self.seen = np.zeros((self.H, self.W), bool)
        self.pose = None; self.zlp = None
        self.create_subscription(Odometry, "/Odometry", self.on_odom, 50)
        self.create_subscription(PointCloud2, P("cloud_topic", "/cloud_registered").value, self.on_cloud, 5)
        self.pub = self.create_publisher(OccupancyGrid, P("map_topic", "/projected_map").value,
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(float(P("publish_interval", 0.5).value), self.publish)
        self.get_logger().info(f"grid {self.W}x{self.H} @ {self.res} m, obstacle band {self.omin}..{self.omax} m above ground")

    def on_odom(self, m):
        p = m.pose.pose.position; self.pose = np.array([p.x, p.y, p.z])
        self.zlp = p.z if self.zlp is None else 0.9 * self.zlp + 0.1 * p.z

    def cell(self, xy):
        return np.floor((xy - np.array([self.ox, self.oy])) / self.res).astype(np.int64)

    def on_cloud(self, m):
        if self.pose is None: return
        n = m.width * m.height
        a = np.frombuffer(bytes(m.data), np.float32).reshape(n, m.point_step // 4)[:, :3]
        a = a[np.isfinite(a).all(1)]
        zr = a[:, 2] - (self.zlp - self.sensor_h)                       # height above ground
        d = np.hypot(a[:, 0] - self.pose[0], a[:, 1] - self.pose[1]); ok = (d < self.max_range) & (d > 0.05)
        occ_pts = a[ok & (zr >= self.omin) & (zr <= self.omax), :2]
        floor_pts = a[ok & (zr < self.omin * 0.7), :2]
        s = self.cell(self.pose[None, :2])[0]
        hits = np.unique(self.cell(occ_pts), axis=0) if len(occ_pts) else np.zeros((0, 2), np.int64)
        flo = np.unique(self.cell(floor_pts), axis=0) if len(floor_pts) else np.zeros((0, 2), np.int64)
        ends = np.concatenate([hits, flo]); is_hit = np.r_[np.ones(len(hits), bool), np.zeros(len(flo), bool)]
        if len(ends) == 0: return
        # sample every ray at half-cell steps; free cells = all samples but the LAST CELL of every ray (obstacle and floor rays):
        # a floor hit at the foot of a wall falls in the wall's own cell, and with ~1 deg of SLAM yaw noise the rays graze
        # thin (0.15 m = 1-2 cell) walls; carving the end cells erased whole stretches of interior walls in the room worlds
        dx, dy = ends[:, 0] - s[0], ends[:, 1] - s[1]; n_steps = np.maximum(np.maximum(np.abs(dx), np.abs(dy)) * 2, 1).astype(int)
        n_keep = np.maximum(n_steps - 2, 0); m = n_keep > 0; ends, is_hit, dx, dy, n_steps, n_keep = ends[m], is_hit[m], dx[m], dy[m], n_steps[m], n_keep[m]
        if len(ends) == 0: return
        idx = np.repeat(np.arange(len(ends)), n_keep); k = np.arange(n_keep.sum()) - np.repeat(np.cumsum(n_keep) - n_keep, n_keep)
        f = k / n_steps[idx]; cx = np.rint(s[0] + dx[idx] * f).astype(np.int64); cy = np.rint(s[1] + dy[idx] * f).astype(np.int64)
        free = np.unique(np.stack([cx, cy], 1), axis=0)
        free = free[(free[:, 0] >= 0) & (free[:, 0] < self.W) & (free[:, 1] >= 0) & (free[:, 1] < self.H)]
        hit_set = set(map(tuple, hits)); free = np.array([c for c in map(tuple, free) if c not in hit_set]) if len(hit_set) else free
        if len(free):
            Lf = self.L[free[:, 1], free[:, 0]]                                # hysteresis: a cell already mapped as occupied loses evidence
            dec = np.where(Lf > self.t_occ, self.l_free * self.occ_keep, self.l_free)  # 4x slower (SLAM yaw noise makes rays from one side cross thin walls seen from the other)
            self.L[free[:, 1], free[:, 0]] = np.maximum(Lf + dec, -self.lclamp); self.seen[free[:, 1], free[:, 0]] = True
        hh = hits[(hits[:, 0] >= 0) & (hits[:, 0] < self.W) & (hits[:, 1] >= 0) & (hits[:, 1] < self.H)]
        self.L[hh[:, 1], hh[:, 0]] = np.minimum(self.L[hh[:, 1], hh[:, 0]] + self.l_occ, self.lclamp); self.seen[hh[:, 1], hh[:, 0]] = True

    def publish(self):
        g = np.full((self.H, self.W), -1, np.int8)
        g[self.seen & (self.L < self.t_free)] = 0; g[self.seen & (self.L > self.t_occ)] = 100
        o = OccupancyGrid(); o.header.stamp = self.get_clock().now().to_msg(); o.header.frame_id = "map"
        o.info.resolution = self.res; o.info.width, o.info.height = self.W, self.H
        o.info.origin.position.x, o.info.origin.position.y = self.ox, self.oy; o.info.origin.orientation.w = 1.0
        o.data = g.ravel().tolist(); self.pub.publish(o)


def main():
    rclpy.init(); n = Projector()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass


if __name__ == "__main__":
    main()
