#!/usr/bin/env python3
"""Images for a sanity check: registered 3D cloud (3 views) + projected 2D map, with the true maze walls overlaid.
usage: render_views.py run.npz out_prefix [x0 y0]   (x0,y0 = sensor start in world coords, default 3.0 -3.5)"""
import sys, pathlib, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
sys.path.insert(0, str(pathlib.Path(__file__).parent)); from world import read_maze, CELL
d = np.load(sys.argv[1]); pre = sys.argv[2]; x0, y0 = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) > 4 else (3.0, -3.5)
rows = read_maze(str(pathlib.Path(__file__).parent.parent / "share/maze_creator/maze.txt"))
P = d["cloud"] * 0.05 + [x0, y0, 0.0]                      # cloud in world xy (z stays in the SLAM frame: sensor start = 0, floor ~ -0.4)
traj = d["gt"][:, 1:4]; est = d["est"][:, 1:4] + [x0, y0, 0.0]
def walls(ax, **kw):
    for r, line in enumerate(rows):
        for c, ch in enumerate(line):
            if ch == "#": ax.add_patch(Rectangle((c * CELL - CELL / 2, -r * CELL - CELL / 2), CELL, CELL, fill=False, lw=0.4, ec=kw.get("ec", "r")))
# --- 3D cloud
fig = plt.figure(figsize=(18, 11))
ax = fig.add_subplot(2, 2, 1); sc = ax.scatter(P[:, 0], P[:, 1], s=0.3, c=P[:, 2], cmap="turbo", vmin=-0.5, vmax=2.1); walls(ax); ax.plot(est[:, 0], est[:, 1], "w-", lw=0.8)
ax.set_aspect("equal"); ax.set_title(f"registered cloud, top view ({len(P)} 5 cm voxels); colour = z (m); red = true wall outline", fontsize=9); fig.colorbar(sc, ax=ax, shrink=0.6)
ax = fig.add_subplot(2, 2, 2); m = (P[:, 1] > -4.3) & (P[:, 1] < -3.2); ax.scatter(P[m, 0], P[m, 2], s=0.4, c="k"); ax.axhline(-0.4, c="g", lw=0.6); ax.axhline(2.0, c="b", lw=0.6)
ax.set_aspect("equal"); ax.set_title("side view x-z of the bottom corridor (y in [-4.3,-3.2]); green = true floor (-0.4), blue = true ceiling (+2.0)", fontsize=9)
ax = fig.add_subplot(2, 2, 3, projection="3d"); sub = P[::max(1, len(P) // 40000)]; ax.scatter(sub[:, 0], sub[:, 1], sub[:, 2], s=0.4, c=sub[:, 2], cmap="turbo", vmin=-0.5, vmax=2.1)
ax.plot(est[:, 0], est[:, 1], est[:, 2], "k-", lw=1); ax.view_init(elev=35, azim=-60); ax.set_box_aspect((6.5, 5.5, 2.5)); ax.set_title("oblique view (black = FAST-LIO trajectory)", fontsize=9)
# --- 2D map
ax = fig.add_subplot(2, 2, 4)
if "grid" in d:
    res, W, H, ox, oy = d["grid_info"]; W, H = int(W), int(H); g = d["grid"].reshape(H, W)
    img = np.full((H, W, 3), 0.6); img[g == 0] = (1, 1, 1); img[g == 100] = (0, 0, 0)
    ax.imshow(img, origin="lower", extent=[ox + x0, ox + x0 + W * res, oy + y0, oy + y0 + H * res]); walls(ax); ax.plot(est[:, 0], est[:, 1], "g-", lw=0.8)
    ax.set_title("projected 2D map: white free, black occupied, grey unknown; red = true wall outline; green = path", fontsize=9)
ax.set_xlim(-0.6, 6.6); ax.set_ylim(-5.0, 0.6); ax.set_aspect("equal")
fig.tight_layout(); fig.savefig(pre + "_views.png", dpi=75); print("wrote", pre + "_views.png")
