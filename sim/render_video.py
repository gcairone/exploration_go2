#!/usr/bin/env python3
"""Render a record_run.py recording: left = accumulated 3D map (slow orbit, ceiling hidden, coloured by height, robot + path), right = 2D map over time
with the robot, its trajectory and the frontier points. usage: render_video.py REC.npz OUT_DIR [--frames 10,50,120] [--fps 30]
Without --frames: renders all snapshots to OUT_DIR/f%04d.png and encodes OUT_DIR/exploration.mp4 (ffmpeg)."""
import sys, os, subprocess, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
d = np.load(sys.argv[1]); out = sys.argv[2]; os.makedirs(out, exist_ok=True)
sel = [int(v) for v in sys.argv[sys.argv.index("--frames") + 1].split(",")] if "--frames" in sys.argv else None
fps = int(sys.argv[sys.argv.index("--fps") + 1]) if "--fps" in sys.argv else 30
t, pose, grids, gi = d["t"], d["pose"], d["grids"], d["ginfo"]; fn = d["front_n"]; fo = np.r_[0, np.cumsum(fn)]; front = d["front"]
vs = float(d["vox_size"]); vox, vt = d["vox"], d["vox_t"]; xyz = ((vox + 0.5) * vs).astype(np.float32)
keep = xyz[:, 2] < 1.7                                           # hide the ceiling (slab at ~+2.0 m above the sensor start) so the inside is visible
xyz, vt = xyz[keep], vt[keep]; order = np.argsort(vt); xyz, vt = xyz[order], vt[order]
H, W = grids.shape[1:]; res = gi[0]; ext = [gi[1], gi[1] + W * res, gi[2], gi[2] + H * res]
cmap2d = ListedColormap([(0.55, 0.55, 0.55), (1, 1, 1), (0, 0, 0)])            # unknown / free / occupied
EL = np.radians(52); AZ0, AZ1 = np.radians(-70), np.radians(-20)
cx, cy = xyz[:, 0].mean(), xyz[:, 1].mean(); R = 0.5 * np.hypot(np.ptp(xyz[:, 0]), np.ptp(xyz[:, 1]))


def project(p, az):
    q = p - np.array([cx, cy, 0.0]); x = q[..., 0] * np.cos(az) - q[..., 1] * np.sin(az); y = q[..., 0] * np.sin(az) + q[..., 1] * np.cos(az)
    return x, q[..., 2] * np.cos(EL) + y * np.sin(EL), y * np.cos(EL) - q[..., 2] * np.sin(EL)      # screen x, screen y, depth (bigger = farther)


fig = plt.figure(figsize=(12.8, 6.4), dpi=100); a3 = fig.add_axes([0.01, 0.02, 0.48, 0.88]); a2 = fig.add_axes([0.52, 0.06, 0.47, 0.84])
frames = sel if sel is not None else range(len(t))
for n, k in enumerate(frames):
    az = AZ0 + (AZ1 - AZ0) * k / max(len(t) - 1, 1)
    a3.clear(); a2.clear(); m = vt <= t[k]; p = xyz[m]
    sx, sy, dep = project(p, az); o = np.argsort(-dep)                                   # far to near
    a3.scatter(sx[o], sy[o], c=p[o, 2], cmap="turbo", vmin=-0.6, vmax=1.7, s=3.2, marker="s", linewidths=0, rasterized=True)
    tr = pose[: k + 1, :3].copy(); tr[:, 2] = -0.4; tx, ty, _ = project(tr, az); a3.plot(tx, ty, "-", color="w", lw=1.4, alpha=0.9)
    rx, ry, _ = project(np.array([pose[k, 0], pose[k, 1], -0.4]), az); a3.plot([rx], [ry], "o", color="red", ms=9, mec="w")
    a3.set_xlim(-R * 1.02, R * 1.02); a3.set_ylim(-R * 0.62, R * 0.62); a3.set_aspect("equal"); a3.set_facecolor("#111"); a3.set_xticks([]); a3.set_yticks([])
    a3.set_title(f"3D map (FAST-LIO)  {len(p):,} voxels, ceiling hidden", fontsize=11)
    g = grids[k]; a2.imshow(np.where(g == -1, 0, np.where(g == 0, 1, 2)), origin="lower", extent=ext, cmap=cmap2d, vmin=0, vmax=2, interpolation="nearest")
    f = front[fo[k]:fo[k + 1]]
    if len(f): a2.plot(f[:, 0], f[:, 1], ".", color="orange", ms=2.5)
    a2.plot(pose[: k + 1, 0], pose[: k + 1, 1], "-", color="#1f77b4", lw=1.3)
    yw = pose[k, 3]; a2.annotate("", xy=(pose[k, 0] + 1.3 * np.cos(yw), pose[k, 1] + 1.3 * np.sin(yw)), xytext=(pose[k, 0], pose[k, 1]), arrowprops=dict(arrowstyle="-|>", color="red", lw=2.5, mutation_scale=18))
    a2.plot([pose[k, 0]], [pose[k, 1]], "o", color="red", ms=11, mec="w", mew=1.5); a2.set_aspect("equal"); a2.set_xticks([]); a2.set_yticks([])
    a2.set_title("2D map (/projected_map): white free, black occupied, grey unknown; orange = frontiers", fontsize=9)
    fig.suptitle(f"t = {t[k]:5.0f} s   (simulated robot, SLAM + Nav2 + frontier exploration)", fontsize=12, y=0.985)
    fig.savefig(os.path.join(out, f"f{k:04d}.png" if sel is not None else f"f{n:04d}.png")); 
    if n % 25 == 0: print("frame", n, "/", len(frames), flush=True)
if sel is None:
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(out, "f%04d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", os.path.join(out, "exploration.mp4")], check=True)
    print("wrote", os.path.join(out, "exploration.mp4"))
