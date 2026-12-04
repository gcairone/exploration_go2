#!/usr/bin/env python3
"""Save /projected_map + local/global costmaps (+ GT pose, maze walls) to a PNG. usage: dump_costmaps.py OUT.png [x0 y0]"""
import sys, pathlib, time
import numpy as np, rclpy, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
SIM = pathlib.Path(__file__).resolve().parents[2]; sys.path.insert(0, str(SIM)); from world import read_maze, CELL   # noqa: E402
ROWS = read_maze(str(SIM.parent / "share/maze_creator/maze.txt"))


def main():
    rclpy.init(); n = Node("dump"); x0, y0 = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (3.0, -3.75)
    q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE); d = {}
    for k, t in (("map", "/projected_map"), ("global", "/global_costmap/costmap"), ("local", "/local_costmap/costmap")):
        n.create_subscription(OccupancyGrid, t, lambda m, k=k: d.__setitem__(k, m), q)
    n.create_subscription(Odometry, "/ground_truth/odom", lambda m: d.__setitem__("gt", (m.pose.pose.position.x, m.pose.pose.position.y)), 5)
    n.create_subscription(Path, "/plan", lambda m: d.__setitem__("plan", m), 5)
    t0 = time.time()
    while time.time() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
    fig, ax = plt.subplots(1, 3, figsize=(18, 6.5))
    for a, k in zip(ax, ("map", "global", "local")):
        m = d.get(k)
        if m is None: a.set_title(k + ": none"); continue
        g = np.array(m.data, dtype=float).reshape(m.info.height, m.info.width); g[g < 0] = np.nan
        r, o = m.info.resolution, m.info.origin.position; ext = [o.x, o.x + m.info.width * r, o.y, o.y + m.info.height * r]
        a.imshow(g, origin="lower", extent=ext, cmap="magma_r", vmin=0, vmax=100, interpolation="nearest"); a.set_facecolor("#cfd8dc")
        for rr, l in enumerate(ROWS):
            for cc, ch in enumerate(l):
                if ch == "#": a.add_patch(Rectangle((cc * CELL - CELL / 2 - x0, -rr * CELL - CELL / 2 - y0), CELL, CELL, fill=False, ec="c", lw=0.6))
        if "gt" in d: a.plot(d["gt"][0] - x0, d["gt"][1] - y0, "g^", ms=9)
        if "plan" in d and d["plan"].poses: pp = np.array([[p.pose.position.x, p.pose.position.y] for p in d["plan"].poses]); a.plot(pp[:, 0], pp[:, 1], "b-", lw=1.5)
        a.set_title(f"{k} (res {r:.2f})"); a.set_xlim(-3.6, 3.6) if k != "local" else None; a.set_ylim(-1.5, 5.5) if k != "local" else None; a.set_aspect("equal")
    fig.tight_layout(); fig.savefig(sys.argv[1], dpi=90); print("saved", sys.argv[1])


if __name__ == "__main__":
    main()
