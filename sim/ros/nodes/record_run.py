#!/usr/bin/env python3
"""Records an exploration run for offline rendering (render_video.py): every SNAP s of simulated time one snapshot of
 - the 2D map (/projected_map, cropped to a fixed window of the map frame), the SLAM pose and the frontier points,
and continuously the accumulated 3D map = FAST-LIO /cloud_registered voxelised at VOX m with the time each voxel was first seen.
usage: record_run.py OUT.npz [snap_s=2] [vox_m=0.1] [window=xmin,xmax,ymin,ymax]    (saves every 30 s and on SIGTERM)"""
import sys, signal
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2


class Rec(Node):
    def __init__(self, out, snap, vox, win):
        super().__init__("record_run", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.out, self.vox, self.win = out, vox, win
        self.known = set(); self.vx = []; self.vt = []; self.n = 0
        self.map = None; self.pose = None; self.front = np.zeros((0, 2), np.float32)
        self.snaps = dict(t=[], pose=[], grid=[], front=[], nvox=[]); self.ginfo = None; self.t0 = None
        self.create_subscription(PointCloud2, "/cloud_registered", self.on_cloud, 5)
        self.create_subscription(OccupancyGrid, "/projected_map", lambda m: setattr(self, "map", m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Odometry, "/Odometry", self.on_odom, 20)
        self.create_subscription(PointCloud2, "/frontiers", self.on_front, 5)
        self.create_timer(snap, self.snapshot); self.create_timer(30.0, self.save)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, p.z, float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))

    def on_front(self, m):
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :2] if m.width else np.zeros((0, 2), np.float32)
        self.front = a.copy()

    def on_cloud(self, m):
        self.n += 1
        if self.n % 2 or self.t0 is None: return                           # every 2nd scan; only once the run has started
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
        v = np.unique(np.floor(a / self.vox).astype(np.int32), axis=0)
        t = self.now() - self.t0; new = []
        for r in v:
            k = (int(r[0]), int(r[1]), int(r[2]))
            if k not in self.known: self.known.add(k); new.append(k)
        if new: self.vx.append(np.array(new, np.int32)); self.vt.append(np.full(len(new), t, np.float32))

    def snapshot(self):
        if self.map is None or self.pose is None: return
        if self.t0 is None: self.t0 = self.now()
        mp = self.map; r = mp.info.resolution; W, H = mp.info.width, mp.info.height; ox, oy = mp.info.origin.position.x, mp.info.origin.position.y
        i0, i1 = int((self.win[0] - ox) / r), int((self.win[1] - ox) / r); j0, j1 = int((self.win[2] - oy) / r), int((self.win[3] - oy) / r)
        g = np.array(mp.data, np.int8).reshape(H, W)[j0:j1, i0:i1]
        self.ginfo = np.array([r, ox + i0 * r, oy + j0 * r])
        s = self.snaps; s["t"].append(self.now() - self.t0); s["pose"].append(self.pose); s["grid"].append(g); s["front"].append(self.front.copy()); s["nvox"].append(len(self.known))

    def save(self):
        if not self.snaps["t"]: return
        vx = np.concatenate(self.vx) if self.vx else np.zeros((0, 3), np.int32); vt = np.concatenate(self.vt) if self.vt else np.zeros(0, np.float32)
        fl = np.array([len(f) for f in self.snaps["front"]]); ff = np.concatenate(self.snaps["front"]) if fl.sum() else np.zeros((0, 2), np.float32)
        np.savez_compressed(self.out, t=np.array(self.snaps["t"]), pose=np.array(self.snaps["pose"]), grids=np.array(self.snaps["grid"]), ginfo=self.ginfo,
                            front=ff, front_n=fl, vox=vx, vox_t=vt, vox_size=self.vox, nvox=np.array(self.snaps["nvox"]))
        self.get_logger().info(f"saved {self.out}: {len(self.snaps['t'])} snapshots, {len(vx)} voxels")


def main():
    out = sys.argv[1]; snap = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0; vox = float(sys.argv[3]) if len(sys.argv) > 3 else 0.1
    win = [float(v) for v in sys.argv[4].split(",")] if len(sys.argv) > 4 else [-5.0, 23.0, -3.0, 17.0]
    rclpy.init(); n = Rec(out, snap, vox, win)
    signal.signal(signal.SIGTERM, lambda *a: (n.save(), sys.exit(0)))
    try: rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit): pass
    n.save()


if __name__ == "__main__":
    main()
