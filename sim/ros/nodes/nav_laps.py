#!/usr/bin/env python3
"""Drive a route (world-coordinate waypoints, densified to <= SPACING m) with Nav2 NavigateToPose goals while recording
GT, /Odometry, cloud and the 2D map like teleop_eval.py (same .npz, so analyze_loop.py / analyze_map.py work).
usage: nav_laps.py OUT.npz route.json [spacing=5]     goals beyond the mapped area are unknown to the planner, hence the spacing."""
import sys, json, time, pathlib
import numpy as np, rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
sys.path.insert(0, str(pathlib.Path(__file__).parent)); from teleop_eval import Teleop   # noqa: E402


class NavLaps(Teleop):
    def __init__(self, out, route_file, spacing):
        super().__init__(out, route_file)
        r = json.load(open(route_file)); self.x0, self.y0 = r["start"]["col"] * 0.5, -r["start"]["row"] * 0.5
        pts = [(self.x0, self.y0)] + [tuple(w) for w in r["waypoints"]]; self.goals = []        # (x, y, index of the route waypoint it ends)
        for k in range(1, len(pts)):
            a, b = np.array(pts[k - 1]), np.array(pts[k]); n = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
            for j in range(1, n + 1): self.goals.append((*(a + (b - a) * j / n), k - 1 if j == n else -1))
        self.gi = 0; self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose"); self.state = "idle"; self.tries = 0; self.fails = []; self.wp_t = []
        self.t_start = time.time()

    def tick(self):
        if self.last is None or not self.nav.server_is_ready():
            return
        if self.state == "idle":
            if self.gi >= len(self.goals):
                self.done_t = self.done_t or time.time()
                if time.time() - self.done_t > 3 and not self.finished: self.finish()
                return
            x, y, _ = self.goals[self.gi]; p = self.last; yaw = 0.0
            if self.gi + 1 < len(self.goals): yaw = float(np.arctan2(self.goals[self.gi + 1][1] - y, self.goals[self.gi + 1][0] - x))
            g = NavigateToPose.Goal(); g.pose = PoseStamped(); g.pose.header.frame_id = "map"
            g.pose.pose.position.x, g.pose.pose.position.y = float(x - self.x0), float(y - self.y0)
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            self.fut = self.nav.send_goal_async(g); self.state = "sent"
        elif self.state == "sent" and self.fut.done():
            h = self.fut.result()
            if not h.accepted: self.end_goal(False)
            else: self.res_fut = h.get_result_async(); self.state = "run"
        elif self.state == "run" and self.res_fut.done():
            self.end_goal(self.res_fut.result().status == GoalStatus.STATUS_SUCCEEDED)

    def end_goal(self, ok):
        x, y, wi = self.goals[self.gi]
        if ok:
            self.get_logger().info(f"goal {self.gi + 1}/{len(self.goals)} ({x:.1f},{y:.1f}) reached at t={self.last[0]:.0f}"); self.tries = 0
            if wi >= 0: self.wp_t.append(self.last[0])
            self.gi += 1
        else:
            self.tries += 1; self.get_logger().warn(f"goal {self.gi + 1}/{len(self.goals)} ({x:.1f},{y:.1f}) failed, try {self.tries}")
            if self.tries >= 3: self.fails.append((self.gi, x, y)); self.wp_t.append(np.nan) if wi >= 0 else None; self.gi += 1; self.tries = 0
        self.state = "idle"


def main():
    rclpy.init(); n = NavLaps(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 5.0)
    try: rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt): pass
    print("failed goals:", n.fails)


if __name__ == "__main__":
    main()
