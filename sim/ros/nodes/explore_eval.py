#!/usr/bin/env python3
"""Passive evaluator of an exploration run: samples coverage of the true traversable area (from the 2D map the robot built),
distance travelled, Nav2 goal outcomes and frontier counts; stops on timeout / coverage / no frontier published for a while.
usage: explore_eval.py OUT_PREFIX MAZE.txt|WORLD.json START_ROW START_COL TIMEOUT_S   (a .json world has its own start; ROW/COL ignored) [map_topic=/projected_map]   (writes OUT.json and OUT.npz)"""
import sys, json, pathlib
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from action_msgs.msg import GoalStatusArray, GoalStatus
from scipy.ndimage import distance_transform_edt, binary_dilation
SIM = pathlib.Path(__file__).resolve().parents[2]; sys.path.insert(0, str(SIM / "core")); from world import read_maze, CELL   # noqa: E402
import worlds   # noqa: E402


class Eval(Node):
    def __init__(self, out, maze, row, col, timeout, topic):
        super().__init__("explore_eval", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.out, self.timeout = out, timeout; self.spec = worlds.load(maze) if maze.endswith(".json") else None
        if self.spec: self.x0, self.y0 = self.spec["start"][:2]; rows = None
        else: rows = read_maze(maze); self.x0, self.y0 = col * CELL, -row * CELL
        self.rows = rows; self.map = None; self.gt = []; self.nfront = 0; self.t_front = None; self.series = []; self.goals = {}
        self.create_subscription(OccupancyGrid, topic, lambda m: setattr(self, "map", m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 20)
        self.create_subscription(PointCloud2, "/frontiers", self.on_front, 5)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self.on_status, 20)
        self.t0 = None; self.gt_cells = None; self.create_timer(5.0, self.sample)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def on_gt(self, m):
        p = m.pose.pose.position; t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None: self.t0 = t
        self.gt.append((t, p.x, p.y))

    def on_front(self, m): self.nfront = m.width; self.t_front = self.now()

    def on_status(self, m):
        for s in m.status_list: self.goals[bytes(s.goal_info.goal_id.uuid).hex()] = s.status

    def truth(self, mp):                                 # traversable ground-truth cells (>= 0.3 m from every wall) on the map grid
        r = mp.info.resolution; W, H = mp.info.width, mp.info.height; ox, oy = mp.info.origin.position.x, mp.info.origin.position.y
        if self.spec: return worlds.traversable(self.spec, ox + self.x0, oy + self.y0, W, H, r)[0]
        yy, xx = np.mgrid[0:H, 0:W]; wx = ox + (xx + 0.5) * r + self.x0; wy = oy + (yy + 0.5) * r + self.y0
        c = np.round(wx / CELL).astype(int); rr = np.round(-wy / CELL).astype(int); nr, nc = len(self.rows), len(self.rows[0])
        ins = (rr >= 0) & (rr < nr) & (c >= 0) & (c < nc); wall = np.ones((H, W), bool); free = np.zeros((H, W), bool)
        for i in range(nr):
            for j in range(nc):
                m = ins & (rr == i) & (c == j)
                if self.rows[i][j] == "#": wall[m] = True
                else: wall[m] = False; free[m] = True
        d = distance_transform_edt(~wall) * r
        return free & (d >= 0.3)

    def sample(self):
        if self.map is None or not self.gt or self.t0 is None: return
        mp = self.map; W, H = mp.info.width, mp.info.height; g = np.array(mp.data, np.int8).reshape(H, W)
        if self.gt_cells is None: self.gt_cells = self.truth(mp)
        free = g == 0; cov_tol = binary_dilation(free, iterations=1)         # 1 cell (0.1 / 0.05 m) tolerance; `coverage_strict` has none
        t = self.gt[-1][0] - self.t0; a = np.array(self.gt); dist = float(np.hypot(*np.diff(a[:, 1:3], axis=0).T).sum())
        st = list(self.goals.values()); n = lambda k: sum(s == k for s in st)
        row = dict(t=round(t, 1), coverage=round(float(cov_tol[self.gt_cells].mean()), 4), coverage_strict=round(float(free[self.gt_cells].mean()), 4), dist_m=round(dist, 1), goals=len(st),
                   succeeded=n(GoalStatus.STATUS_SUCCEEDED), aborted=n(GoalStatus.STATUS_ABORTED), canceled=n(GoalStatus.STATUS_CANCELED), frontier_pts=self.nfront)
        self.series.append(row); self.get_logger().info(str(row))
        quiet = self.t_front is not None and self.now() - self.t_front > 90 and t > 120      # scanner publishes only while frontiers exist
        if t > self.timeout or row["coverage_strict"] >= 0.985 or quiet: self.finish("timeout" if t > self.timeout else "coverage" if row["coverage_strict"] >= 0.985 else "no frontiers for 90 s")

    def finish(self, why):
        mp = self.map; json.dump(dict(stop=why, series=self.series), open(self.out + ".json", "w"), indent=1)
        np.savez_compressed(self.out + ".npz", gt=np.array([[t, x, y, 0, 1, 0, 0, 0] for t, x, y in self.gt]), grid=np.array(mp.data, np.int8),
                            grid_info=np.array([mp.info.resolution, mp.info.width, mp.info.height, mp.info.origin.position.x, mp.info.origin.position.y]))
        self.get_logger().info(f"stop: {why}; saved {self.out}"); raise SystemExit


def main():
    rclpy.init(); n = Eval(sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]), sys.argv[6] if len(sys.argv) > 6 else "/projected_map")
    try: rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt): pass


if __name__ == "__main__":
    main()
