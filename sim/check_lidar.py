"""Sanity check of the Mid-360 + IMU model: standing IMU stats, accumulated map vs. no-deskew map, wall-face accuracy."""
import sys, time; import pathlib; HERE = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from go2_sim import Go2Sim
from world import read_maze, maze_edit, compose, cell_xy
from mid360 import SensorRig, add_imu_site
rows = read_maze(str(HERE.parent / "share/maze_creator/maze.txt"))
x, y = cell_xy(7, 6)
sim = Go2Sim(world_edit=compose(maze_edit(rows), add_imu_site()), start=(x, y, 0.0)); rig = SensorRig(sim)
sim.advance(1.5); rig._buf = []; rig._poses = []; rig._t0 = None; rig.next_tick = sim.data.time + rig.tick
imus, scans = rig.advance(1.0)
a = np.array([i[1] for i in imus]); g = np.array([i[2] for i in imus])
print("standing IMU acc mean", a.mean(0).round(3), "norm %.3f" % np.linalg.norm(a.mean(0)), "std", a.std(0).round(4), "| gyro mean", g.mean(0).round(4), "std", g.std(0).round(4))
# drive: forward then turn, accumulate with GT per-packet poses (deskewed) and without (single pose per scan)
plan = [(4.0, (0.3, 0, 0)), (3.0, (0.0, 0, 0.6)), (4.0, (0.3, 0, 0))]
allimu = list(imus); sc = list(scans); t0 = time.time()
for dur, c in plan:
    sim.set_cmd_vel(*c); i, s = rig.advance(dur); allimu += i; sc += s
print("sim %.0f s of driving in %.0f s wall; %d scans; pts/scan mean %d" % (sum(d for d, _ in plan), time.time() - t0, len(sc), np.mean([len(s['points']) for s in sc])))
imuarr = np.array([np.linalg.norm(i[1]) for i in allimu]); print("walking IMU |acc| mean %.2f std %.2f max %.1f; gyro rms %.3f rad/s" % (imuarr.mean(), imuarr.std(), imuarr.max(), np.sqrt(np.mean([np.sum(i[2]**2) for i in allimu]))))
def world_pts(s, deskew):
    P = s["points"].astype(float)
    T = s["gt_poses"][s["pkt"]] if deskew else np.repeat(s["gt_poses"][-1][None], len(P), 0)
    return np.einsum("nij,nj->ni", T[:, :3, :3], P) + T[:, :3, 3]
fig, ax = plt.subplots(1, 3, figsize=(18, 6))
for k, (deskew, title) in enumerate([(True, "accumulated, per-point GT pose (truth)"), (False, "accumulated, ONE pose per scan (no deskew: shows motion distortion)")]):
    W = np.concatenate([world_pts(s, deskew) for s in sc]); m = (W[:, 2] > 0.05) & (W[:, 2] < 1.4)
    ax[k].scatter(W[m, 0], W[m, 1], s=0.05, c="k"); ax[k].set_aspect("equal"); ax[k].set_title(title, fontsize=9)
W = np.concatenate([world_pts(s, True) for s in sc])
# wall thickness: points near the outer wall x = 6*0.5 + 0.25 = 3.25 (east wall inner face at col 12 -> x=6.0-0.25=5.75)
east = W[(np.abs(W[:, 0] - 5.75) < 0.2) & (W[:, 2] > 0.3) & (W[:, 2] < 1.2)]; print("east wall face x: mean %.3f std %.3f (true 5.750) n=%d" % (east[:, 0].mean(), east[:, 0].std(), len(east)))
s0 = sc[len(sc)//2]; P = s0["points"]; ax[2].scatter(P[:, 0], P[:, 1], s=0.3, c=P[:, 2], cmap="viridis"); ax[2].set_aspect("equal"); ax[2].set_title("one scan, sensor frame (colour = z)", fontsize=9)
fig.tight_layout(); fig.savefig(str(HERE / "media/lidar_check.png"), dpi=80)
