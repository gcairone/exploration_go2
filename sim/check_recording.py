#!/usr/bin/env python3
"""Sanity checks of a record_run.py recording before it is rendered. usage: check_recording.py REC.npz [maze.txt start_x start_y]"""
import sys, pathlib, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent)); from world import read_maze, CELL
d = np.load(sys.argv[1]); t, pose, grids, gi = d["t"], d["pose"], d["grids"], d["ginfo"]; vox, vt, vs = d["vox"], d["vox_t"], float(d["vox_size"])
ok = True
def chk(name, cond, info=""):
    global ok; ok &= bool(cond); print(f"[{'OK ' if cond else 'BAD'}] {name} {info}")
dt = np.diff(t); print(f"snapshots {len(t)}, span {t[0]:.0f}-{t[-1]:.0f} s, grid crop {grids.shape[1:]} @ {gi[0]:.2f} m, {len(vox)} voxels")
chk("regular sampling", dt.max() < 3.5 and dt.min() > 0.5, f"(dt min {dt.min():.2f} max {dt.max():.2f} s)")
step = np.hypot(*np.diff(pose[:, :2], axis=0).T); chk("pose continuous (no jumps)", step.max() < 1.0, f"(max step {step.max():.2f} m per snapshot, path {step.sum():.1f} m)")
known = (grids != -1).sum(axis=(1, 2)); chk("2D map grows", known[-1] > known[0] * 1.5 and (np.diff(known) > -0.02 * known[1:]).all(), f"(known cells {known[0]} -> {known[-1]})")
chk("3D map grows monotonically", (np.diff(d['nvox']) >= 0).all() and d['nvox'][-1] > 5 * max(d['nvox'][0], 1), f"(voxels {d['nvox'][0]} -> {d['nvox'][-1]})")
chk("voxel times within the run", vt.min() >= 0 and vt.max() <= t[-1] + 3, f"(first seen {vt.min():.1f}..{vt.max():.1f} s)")
xyz = (vox + 0.5) * vs; print(f"3D extent x {xyz[:,0].min():.1f}..{xyz[:,0].max():.1f}, y {xyz[:,1].min():.1f}..{xyz[:,1].max():.1f}, z {xyz[:,2].min():.1f}..{xyz[:,2].max():.1f} m (map frame = sensor start)")
zl, zh = np.percentile(xyz[:, 2], [0.5, 99.5]); chk("3D z range plausible: 0.5-99.5 % of voxels within -1.0..2.6 m (floor ~ -0.4, ceiling ~ +2.0; a few outliers beyond are ignored)", zl > -1.0 and zh < 2.6, f"({zl:.2f}..{zh:.2f})")
chk("robot inside the 2D window", ((pose[:, 0] > gi[1]) & (pose[:, 0] < gi[1] + grids.shape[2] * gi[0]) & (pose[:, 1] > gi[2]) & (pose[:, 1] < gi[2] + grids.shape[1] * gi[0])).all())
fn = d["front_n"]; print(f"frontier points per snapshot: min {fn.min()} median {int(np.median(fn))} max {fn.max()}")
if len(sys.argv) > 4:
    from scipy.ndimage import distance_transform_edt
    rows = read_maze(sys.argv[2]); x0, y0 = float(sys.argv[3]), float(sys.argv[4]); r_ = 0.05
    wall = np.zeros((int(len(rows) * CELL / r_) + 40, int(len(rows[0]) * CELL / r_) + 40), bool)       # fine wall mask, world frame, +20 cells margin
    for i_, line in enumerate(rows):
        for j_, ch in enumerate(line):
            if ch == "#": wall[20 + int(round((-i_ * CELL - CELL / 2 + len(rows) * CELL) / r_)): 20 + int(round((-i_ * CELL + CELL / 2 + len(rows) * CELL) / r_)),
                               20 + int(round((j_ * CELL - CELL / 2 + 0.5 * CELL) / r_)): 20 + int(round((j_ * CELL + CELL / 2 + 0.5 * CELL) / r_))] = True
    dist = (distance_transform_edt(~wall) + distance_transform_edt(wall)) * r_      # distance to the wall SURFACE (outside or inside)
    side = (xyz[:, 2] > 0.1) & (xyz[:, 2] < 1.6); pts = xyz[side][:: max(1, side.sum() // 12000)]; best = (9, 0, 0, 0, 0)
    def score(dx, dy, yaw):
        c, s_ = np.cos(yaw), np.sin(yaw); px = pts[:, 0] * c - pts[:, 1] * s_; py = pts[:, 0] * s_ + pts[:, 1] * c       # rotate about the SLAM origin (start)
        wx = px + x0 + dx + 0.5 * CELL; wy = py + y0 + dy + len(rows) * CELL
        ii = np.clip((wy / r_).astype(int) + 20, 0, dist.shape[0] - 1); jj = np.clip((wx / r_).astype(int) + 20, 0, dist.shape[1] - 1); v = dist[ii, jj]
        score.last = v
        return np.median(v), np.mean(v <= 0.15)
    for yaw in np.radians(np.arange(-3, 3.01, 0.5)):
        for dx in np.arange(-0.5, 0.51, 0.1):
            for dy in np.arange(-0.5, 0.51, 0.1):
                m, f = score(dx, dy, yaw)
                if m < best[0]: best = (m, f, dx, dy, yaw)
    for _ in range(2):                                                   # local refinement
        m0, f0, dx0, dy0, yaw0 = best
        for yaw in yaw0 + np.radians(np.arange(-0.5, 0.51, 0.1)):
            for dx in dx0 + np.arange(-0.1, 0.11, 0.025):
                for dy in dy0 + np.arange(-0.1, 0.11, 0.025):
                    m, f = score(dx, dy, yaw)
                    if m < best[0]: best = (m, f, dx, dy, yaw)
    print(f"3D wall-height points vs true wall surface after best rigid transform (shift {best[2]:+.2f},{best[3]:+.2f} m, yaw {np.degrees(best[4]):+.2f} deg): median distance {100*best[0]:.1f} cm, {100*best[1]:.0f} % within 15 cm")
    score(best[2], best[3], best[4]); v = score.last; pc = np.percentile(v, [25, 50, 75, 90, 95]); w30 = np.mean(v <= 0.30)
    print(f"distance percentiles 25/50/75/90/95: {', '.join(f'{100*q:.0f}' for q in pc)} cm; within 30 cm: {100*w30:.0f} % (voxel size {100*vs:.0f} cm, SLAM yaw wobble during turns smears walls)")
    best = (best[0], w30)
    chk("3D cloud matches the maze walls (>= 85 % of wall points within 30 cm of a true wall surface)", best[1] >= 0.85)
print("RECORDING OK" if ok else "RECORDING HAS PROBLEMS")
fl = xyz[(xyz[:, 2] < 0.1)]; print(f"floor-level voxels (z < 0.1 m): {len(fl)}; their z: 5-95 % range {np.percentile(fl[:,2],5):.2f}..{np.percentile(fl[:,2],95):.2f} m (true floor at about -0.4)")
