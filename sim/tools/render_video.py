#!/usr/bin/env python3
"""Render a record_run.py recording: left = accumulated 3D map (fixed camera, ceiling hidden, coloured by height, robot + path), right = the 2D map over time
drawn on the floor plane with the SAME camera (so the two panels overlap), with the robot, its trajectory and the frontier points.
usage: render_video.py REC.npz OUT_DIR [--frames 10,50,120] [--fps 30] [--az -28] [--el 55] [--zcut 2.1] [--name 'world'] [--ss 3]
Without --frames: renders all snapshots to OUT_DIR/f%04d.png and encodes OUT_DIR/exploration.mp4 (ffmpeg)."""
import sys, os, io, subprocess, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from PIL import Image
from matplotlib.colors import ListedColormap
d = np.load(sys.argv[1]); out = sys.argv[2]; os.makedirs(out, exist_ok=True)
sel = [int(v) for v in sys.argv[sys.argv.index("--frames") + 1].split(",")] if "--frames" in sys.argv else None
fps = int(sys.argv[sys.argv.index("--fps") + 1]) if "--fps" in sys.argv else 30
t, pose, grids, gi = d["t"], d["pose"], d["grids"], d["ginfo"]; fn = d["front_n"]; fo = np.r_[0, np.cumsum(fn)]; front = d["front"]
vs = float(d["vox_size"]); vox, vt = d["vox"], d["vox_t"]; xyz = ((vox + 0.5) * vs).astype(np.float32)
arg = lambda k, dflt: float(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else dflt
SS = int(arg("--ss", 3))                                        # supersampling factor of the 1280x640 frames
_h, _e = np.histogram(xyz[xyz[:, 2] < 0, 2], bins=np.arange(-1.5, 0.01, 0.05)); ZF = _e[_h.argmax()] + 0.025    # floor = densest layer below the sensor
ZC = ZF + arg("--zcut", 2.1)                                    # hide everything higher than 2.1 m above the floor (ceilings from 2.3 m) so the inside is visible
keep = xyz[:, 2] < ZC
xyz, vt = xyz[keep], vt[keep]; order = np.argsort(vt); xyz, vt = xyz[order], vt[order]
H, W = grids.shape[1:]; res = gi[0]; EX, EY = gi[1] + np.arange(W + 1) * res, gi[2] + np.arange(H + 1) * res     # cell edges of the 2D grid
NAME = (sys.argv[sys.argv.index('--name') + 1] + ':   ') if '--name' in sys.argv else ''
cmap2d = ListedColormap([(0.5, 0.5, 0.53), (1, 1, 1), (0, 0, 0)])               # unknown / free / occupied (unknown mid grey: walls next to it stay visible)
AZ, EL = np.radians(arg("--az", -28)), np.radians(arg("--el", 55))          # fixed camera
cx, cy = 0.5 * (xyz[:, 0].min() + xyz[:, 0].max()), 0.5 * (xyz[:, 1].min() + xyz[:, 1].max())


def project(p, az=AZ):
    q = p - np.array([cx, cy, 0.0]); x = q[..., 0] * np.cos(az) - q[..., 1] * np.sin(az); y = q[..., 0] * np.sin(az) + q[..., 1] * np.cos(az)
    return x, q[..., 2] * np.cos(EL) + y * np.sin(EL), y * np.cos(EL) - q[..., 2] * np.sin(EL)      # screen x, screen y, depth (bigger = farther)


fig = plt.figure(figsize=(12.8, 6.4), dpi=100); a3 = fig.add_axes([0.005, 0.01, 0.49, 0.89]); a2 = fig.add_axes([0.505, 0.01, 0.49, 0.89])
bx, by, _ = project(xyz); bx0, bx1, by0, by1 = bx.min(), bx.max(), by.min(), by.max(); pad = 0.04 * (bx1 - bx0)    # whole final map fits in the frame from the first frame
asp = 0.49 * 12.8 / (0.89 * 6.4); w = max(bx1 - bx0 + 2 * pad, (by1 - by0 + 2 * pad) * asp); h = w / asp
XL, YL = (0.5 * (bx0 + bx1) - w / 2, 0.5 * (bx0 + bx1) + w / 2), (0.5 * (by0 + by1) - h / 2, 0.5 * (by0 + by1) + h / 2)
# the floor plane z=ZF in screen coordinates is an affine map of (x, y): the 2D grid is drawn with it (pcolormesh + Affine2D)
from matplotlib.transforms import Affine2D
_o = np.array(project(np.array([0.0, 0.0, ZF]))); _x = np.array(project(np.array([1.0, 0.0, ZF]))) - _o; _y = np.array(project(np.array([0.0, 1.0, ZF]))) - _o
FLOOR = Affine2D.from_values(_x[0], _x[1], _y[0], _y[1], _o[0], _o[1])
frames = sel if sel is not None else range(len(t))
for n, k in enumerate(frames):
    a3.clear(); a2.clear(); m = vt <= t[k]; p = xyz[m]
    sx, sy, dep = project(p); o = np.argsort(-dep)                                   # far to near
    a3.scatter(sx[o], sy[o], c=p[o, 2], cmap="turbo", vmin=ZF + 0.08, vmax=ZC, s=3.2, marker="s", linewidths=0, rasterized=True)
    tr = pose[: k + 1, :3].copy(); tr[:, 2] = ZF; tx, ty, _ = project(tr); a3.plot(tx, ty, "-", color="w", lw=1.4, alpha=0.9)
    rx, ry, _ = project(np.array([pose[k, 0], pose[k, 1], ZF])); a3.plot([rx], [ry], "o", color="red", ms=9, mec="w")
    a3.set_xlim(*XL); a3.set_ylim(*YL); a3.set_aspect("equal"); a3.set_facecolor("#111"); a3.set_xticks([]); a3.set_yticks([])
    a3.set_title(f"3D map (FAST-LIO)  {len(p):,} voxels, ceiling hidden", fontsize=11)
    g = grids[k]; a2.set_facecolor("#111")
    # pcolormesh, not imshow: imshow resamples the sheared image and drops 1-3 cell walls; a quad per cell keeps them
    a2.pcolormesh(EX, EY, np.where(g == -1, 0, np.where(g == 0, 1, 2)), cmap=cmap2d, vmin=0, vmax=2, shading="flat", antialiased=False, linewidth=0, transform=FLOOR + a2.transData)
    f = front[fo[k]:fo[k + 1]]
    if len(f): fx, fy, _ = project(np.c_[f[:, 0], f[:, 1], np.full(len(f), ZF)]); a2.plot(fx, fy, ".", color="orange", ms=2.5)
    tx, ty, _ = project(np.c_[pose[: k + 1, 0], pose[: k + 1, 1], np.full(k + 1, ZF)]); a2.plot(tx, ty, "-", color="#1f77b4", lw=1.6)
    yw = pose[k, 3]; hx, hy, _ = project(np.array([[pose[k, 0], pose[k, 1], ZF], [pose[k, 0] + 1.3 * np.cos(yw), pose[k, 1] + 1.3 * np.sin(yw), ZF]]))
    a2.annotate("", xy=(hx[1], hy[1]), xytext=(hx[0], hy[0]), arrowprops=dict(arrowstyle="-|>", color="red", lw=2.5, mutation_scale=18))
    a2.plot([hx[0]], [hy[0]], "o", color="red", ms=9, mec="w", mew=1.2); a2.set_xlim(*XL); a2.set_ylim(*YL); a2.set_aspect("equal"); a2.set_xticks([]); a2.set_yticks([])
    a2.set_title("2D map (/projected_map, same camera): grey unknown, white free, black occupied; orange = frontiers", fontsize=8.5)
    fig.suptitle(f"{NAME}t = {t[k]:5.0f} s   (simulated Go2, FAST-LIO + Nav2 + frontier exploration)", fontsize=12, y=0.985)
    # supersampling: draw at SSx the resolution and average down (box filter), otherwise 0.1 m cells are ~1.5 px and thin walls drop out
    buf = io.BytesIO(); fig.savefig(buf, dpi=100 * SS, format="png"); buf.seek(0)
    Image.open(buf).convert("RGB").resize((1280, 640), Image.BOX).save(os.path.join(out, f"f{k:04d}.png" if sel is not None else f"f{n:04d}.png"))
    if n % 25 == 0: print("frame", n, "/", len(frames), flush=True)
if sel is None:
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(out, "f%04d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", os.path.join(out, "exploration.mp4")], check=True)
    print("wrote", os.path.join(out, "exploration.mp4"))
