#!/usr/bin/env python3
"""Manual-goal test of Nav2 on the simulated Go2 + planner stress test, evaluated against the maze ground truth.
usage: nav_goals_test.py OUT.json [x0 y0]     goals are given in WORLD (maze) coordinates, converted to the map frame
(map = SLAM frame = sensor start frame, yaw 0)."""
import json, sys, time, pathlib
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from action_msgs.msg import GoalStatus

SIM = pathlib.Path(__file__).resolve().parents[2]; sys.path.insert(0, str(SIM)); from world import read_maze, CELL   # noqa: E402
ROWS = read_maze(str(SIM.parent / "share/maze_creator/maze.txt"))
WALLS = [(c * CELL, -r * CELL) for r, l in enumerate(ROWS) for c, ch in enumerate(l) if ch == "#"]


def wall_dist(x, y):   # distance to the nearest wall surface (0 inside a wall)
    d = []
    for cx, cy in WALLS:
        dx, dy = max(abs(x - cx) - CELL / 2, 0), max(abs(y - cy) - CELL / 2, 0); d.append(np.hypot(dx, dy))
    return min(d)


class Test(Node):
    def __init__(self, out, x0, y0):
        super().__init__("nav_goals_test", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.out, self.x0, self.y0 = out, x0, y0
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose"); self.plan = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.gt = None; self.clear = []; self.res = {"goals": [], "planner": []}
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 20)
        self.map = None; self.trace = []; self.cmd = (0.0, 0.0, 0.0)
        self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "cmd", (m.linear.x, m.linear.y, m.angular.z)), 10)
        self.create_subscription(OccupancyGrid, "/projected_map", lambda m: setattr(self, "map", m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

    def on_gt(self, m):
        p = m.pose.pose.position; self.gt = (p.x, p.y); q = m.pose.pose.orientation
        self.trace.append((round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 2), round(p.x, 3), round(p.y, 3), round(float(np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))), 2), *map(lambda v: round(v, 2), self.cmd)))
        self.clear.append(wall_dist(p.x, p.y))

    def spin_until(self, fut, timeout):
        t0 = time.time()
        while rclpy.ok() and not fut.done() and time.time() - t0 < timeout: rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done()

    def pose(self, wx, wy, yaw=0.0):
        p = PoseStamped(); p.header.frame_id = "map"; p.pose.position.x = wx - self.x0; p.pose.position.y = wy - self.y0
        p.pose.orientation.z, p.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2)); return p

    def go(self, name, wx, wy, yaw=0.0, timeout=150):
        g = NavigateToPose.Goal(); g.pose = self.pose(wx, wy, yaw); self.clear = []; self.trace = []; t0 = time.time()
        fut = self.nav.send_goal_async(g); self.spin_until(fut, 10)
        h = fut.result()
        if h is None or not h.accepted:
            r = dict(name=name, goal=(wx, wy), accepted=False, status="REJECTED", secs=round(time.time() - t0, 1)); self.res["goals"].append(r); print(r, flush=True); return r
        rf = h.get_result_async(); done = self.spin_until(rf, timeout)
        if not done: h.cancel_goal_async(); self.spin_until(h.cancel_goal_async(), 5)
        st = rf.result().status if done else -1
        names = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED", GoalStatus.STATUS_CANCELED: "CANCELED"}
        err = float(np.hypot(self.gt[0] - wx, self.gt[1] - wy)) if self.gt else None; self.res.setdefault('traces', {})[name] = self.trace[::10]
        r = dict(name=name, goal=(wx, wy), accepted=True, status=names.get(st, "TIMEOUT" if not done else str(st)), secs=round(time.time() - t0, 1),
                 final_err_m=None if err is None else round(err, 3), min_wall_clearance_m=round(min(self.clear), 3) if self.clear else None)
        self.res["goals"].append(r); print(r, flush=True); return r

    def plan_to(self, wx, wy):
        g = ComputePathToPose.Goal(); g.goal = self.pose(wx, wy); g.use_start = False; t0 = time.time()
        fut = self.plan.send_goal_async(g); self.spin_until(fut, 5); h = fut.result()
        if h is None or not h.accepted: return "REJECTED", time.time() - t0, None
        rf = h.get_result_async(); done = self.spin_until(rf, 10)
        if not done: return "HANG", time.time() - t0, None
        res = rf.result(); ok = res.status == GoalStatus.STATUS_SUCCEEDED
        path = np.array([[p.pose.position.x + self.x0, p.pose.position.y + self.y0] for p in res.result.path.poses]) if ok else None
        return ("OK" if ok and len(path) > 1 else "FAIL"), time.time() - t0, path

    def known_free(self, wx, wy):
        m = self.map; r = m.info.resolution; i = int((wx - self.x0 - m.info.origin.position.x) / r); j = int((wy - self.y0 - m.info.origin.position.y) / r)
        return 0 <= i < m.info.width and 0 <= j < m.info.height and m.data[j * m.info.width + i] == 0

    def battery(self, n, seed=1):
        rng = np.random.default_rng(seed); k = 0
        while k < n:
            wx, wy = rng.uniform(0.3, 5.7), rng.uniform(-4.2, -0.3)
            if wall_dist(wx, wy) < 0.3 or not self.known_free(wx, wy) or np.hypot(wx - self.gt[0], wy - self.gt[1]) < 1.5: continue
            k += 1; self.go(f"valid #{k}", float(wx), float(wy), float(rng.uniform(-3, 3)), timeout=90)

    def planner_stress(self):
        n = {"free_ok": 0, "free_fail": 0, "bad_ok": 0, "bad_rejected": 0, "hang": 0}; viol = 0; times = []; paths = 0; worst = 9.0; fails = []
        for wx in np.arange(0.5, 5.8, 0.5):
            for wy in np.arange(-4.25, -0.2, 0.5):
                d = wall_dist(wx, wy); status, dt, path = self.plan_to(wx, wy); times.append(dt)
                good = d >= 0.3
                if status == "HANG": n["hang"] += 1; continue
                if good: n["free_ok" if status == "OK" else "free_fail"] += 1
                else: n["bad_ok" if status == "OK" else "bad_rejected"] += 1
                if good and status != "OK": fails.append((round(wx, 2), round(wy, 2), round(d, 2)))
                if status == "OK" and path is not None:
                    paths += 1; dm = min(wall_dist(x, y) for x, y in path[::2]); worst = min(worst, dm); viol += dm < 0.15
        self.res["planner"] = dict(counts=n, paths=paths, paths_closer_than_15cm_to_wall=int(viol), min_clearance_on_paths_m=round(float(worst), 3),
                                   plan_time_ms_median=round(1e3 * float(np.median(times)), 0), plan_time_ms_max=round(1e3 * float(np.max(times)), 0), free_goals_failed=fails[:12])
        print("PLANNER", self.res["planner"], flush=True)


def main():
    rclpy.init(); x0, y0 = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (3.0, -3.75)
    t = Test(sys.argv[1], x0, y0)
    print("waiting for action servers...", flush=True); t.nav.wait_for_server(timeout_sec=60); t.plan.wait_for_server(timeout_sec=60)
    while t.map is None or t.gt is None: rclpy.spin_once(t, timeout_sec=0.2)
    time.sleep(5)
    mode = __import__("os").environ.get("MODE", "scripted")
    if mode == "battery":
        t.battery(int(__import__("os").environ.get("N", "12")))
        plan = [("INVALID: inside a wall", 3.25, -2.0), ("INVALID: outside the maze", 9.0, -3.75), ("INVALID: far unknown (beyond map)", 8.0, 2.0)]
    else:
        plan = [("east end of corridor", 5.0, -3.75), ("west end of corridor", 0.8, -3.75), ("back to centre", 3.0, -3.75),
                ("side corridor entrance", 3.75, -3.75), ("side corridor, up", 3.75, -1.8),
                ("INVALID: inside a wall", 3.25, -2.0), ("INVALID: outside the maze", 9.0, -3.75)]
    for name, wx, wy in plan: t.go(name, wx, wy)
    if not __import__("os").environ.get("NOSTRESS"): t.planner_stress()
    json.dump(t.res, open(t.out, "w"), indent=1); print("saved", t.out)


if __name__ == "__main__":
    main()
