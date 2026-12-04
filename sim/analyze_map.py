#!/usr/bin/env python3
"""Compare the 2D occupancy map built from FAST-LIO's cloud with the maze ground truth.
usage: analyze_map.py run.npz out.png [maze.txt] [start_x start_y]   (map frame = sensor start frame, yaw 0)"""
import sys, pathlib, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, str(pathlib.Path(__file__).parent)); from world import read_maze, CELL
d = np.load(sys.argv[1]); maze = sys.argv[3] if len(sys.argv) > 3 else str(pathlib.Path(__file__).parent.parent / "share/maze_creator/maze.txt")
x0, y0 = (float(sys.argv[4]), float(sys.argv[5])) if len(sys.argv) > 5 else (3.0, -3.5)
rows = read_maze(maze); res, W, H, ox, oy = d["grid_info"]; W, H = int(W), int(H); g = d["grid"].reshape(H, W)
yy, xx = np.mgrid[0:H, 0:W]; cx = ox + (xx + 0.5) * res + x0; cy = oy + (yy + 0.5) * res + y0     # cell centres in WORLD coords
col = np.round(cx / CELL).astype(int); row = np.round(-cy / CELL).astype(int)
inside = (row >= 0) & (row < len(rows)) & (col >= 0) & (col < len(rows[0]))
wall = np.zeros((H, W), bool); free_gt = np.zeros((H, W), bool)
for r in range(len(rows)):
    for c in range(len(rows[0])):
        m = (row == r) & (col == c) & inside
        (wall if rows[r][c] == "#" else free_gt).__setitem__(m, True)
# distance (m) from each cell centre to the nearest wall surface
from scipy.ndimage import distance_transform_edt
dist_wall = distance_transform_edt(~wall) * res; dist_free = distance_transform_edt(~free_gt) * res
known = g != -1; occ = g == 100; free = g == 0
traj = d["gt"][:, 1:3]; 
tx = ((traj[:, 0] - x0 - ox) / res).astype(int); ty = ((traj[:, 1] - y0 - oy) / res).astype(int)
near_path = np.zeros((H, W), bool)
for a, b in zip(tx, ty): near_path[max(b-8, 0):b+9, max(a-8, 0):a+9] = True      # within ~0.8 m of the path
print(f"map {W}x{H} @ {res:.2f} m | known {known.sum()} cells: occupied {occ.sum()}, free {free.sum()}, unknown(-1) {(~known).sum()}")
print(f"occupied cells: {100*np.mean(dist_wall[occ] <= 0.15):.1f}% lie within 15 cm of a true wall (precision); {100*np.mean(dist_wall[occ] > 0.3):.1f}% farther than 30 cm (false obstacles)")
print(f"free cells: {100*np.mean(wall[free]):.1f}% fall inside a wall (error), {100*np.mean(~inside[free]):.1f}% outside the maze")
gt_trav = free_gt & near_path & (dist_wall > 0.25)       # traversable cells (>=25 cm from walls) near the driven path
print(f"traversable cells near the driven path: {gt_trav.sum()} -> mapped free {100*np.mean(free[gt_trav]):.1f}%, unknown {100*np.mean(~known[gt_trav]):.1f}%, occupied {100*np.mean(occ[gt_trav]):.1f}%")
walls_vis = wall & (dist_free <= 0.15)                    # wall boundary cells (those touching free space)
print(f"wall boundary cells recovered as occupied (within 10 cm): {100*np.mean(distance_transform_edt(~occ)[walls_vis]*res <= 0.10):.1f}%")
# the map frame is the SLAM start frame: a small rigid error acquired early (e.g. 0.25 m) shifts the WHOLE map. Score internal consistency by also
# searching the best translation (+-0.6 m) of the map onto the true walls: what remains is wall doubling / bending = what a loop closure would fix.
if "--align" in sys.argv:
    from scipy.ndimage import shift as ndshift
    best = (0, 0, -1)
    for dx in np.arange(-0.6, 0.61, 0.05):
        for dy in np.arange(-0.6, 0.61, 0.05):
            sc = np.mean(dist_wall[np.roll(np.roll(occ, int(round(dy / res)), 0), int(round(dx / res)), 1)] <= 0.15)
            if sc > best[2]: best = (dx, dy, sc)
    occ_a = np.roll(np.roll(occ, int(round(best[1] / res)), 0), int(round(best[0] / res)), 1)
    print(f"BEST rigid shift of the map: dx={best[0]:+.2f} dy={best[1]:+.2f} m -> occupied precision {100*best[2]:.1f}% (before {100*np.mean(dist_wall[occ] <= 0.15):.1f}%), "
          f"false obstacles (>30 cm from a wall) {100*np.mean(dist_wall[occ_a] > 0.3):.1f}%, wall boundary recovered {100*np.mean(distance_transform_edt(~occ_a)[walls_vis]*res <= 0.10):.1f}%")
img = np.full((H, W, 3), 0.55); img[free] = (1, 1, 1); img[occ] = (0, 0, 0)
fig, ax = plt.subplots(1, 2, figsize=(14, 6))
ext = [ox + x0, ox + x0 + W * res, oy + y0, oy + y0 + H * res]
ax[0].imshow(img, origin="lower", extent=ext); ax[0].plot(traj[:, 0], traj[:, 1], "g-", lw=0.8); ax[0].set_title("projected 2D map (white=free, black=occupied, grey=unknown)", fontsize=9)
ov = img.copy(); ov[wall & ~occ] = (1, .6, .6); ov[wall & occ] = (0, .6, 0)
ax[1].imshow(ov, origin="lower", extent=ext); ax[1].set_title("true walls overlay: red=missing, green=hit", fontsize=9)
nr_, nc_ = len(rows), len(rows[0])
for a in ax: a.set_xlim(-0.5, nc_ * CELL); a.set_ylim(-nr_ * CELL, 0.5)
fig.tight_layout(); fig.savefig(sys.argv[2], dpi=80)
