#!/usr/bin/env python3
"""ATE/drift of FAST-LIO vs ground truth + map plot.  usage: analyze_slam.py run.npz out.png"""
import sys, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
d = np.load(sys.argv[1]); gt, est, cloud = d["gt"], d["est"], d["cloud"]
def quat_R(q):
    w, x, y, z = q; return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
# FAST-LIO's world frame = sensor frame at its first scan (gravity aligned). Match est stamps to GT by interpolation.
t0 = est[0, 0]; g = np.array([np.interp(est[:, 0], gt[:, 0], gt[:, k]) for k in (1, 2, 3)]).T
Rg0 = quat_R(gt[np.argmin(np.abs(gt[:, 0] - t0)), 4:8]); pg0 = g[0]
# initial orientation: FAST-LIO aligns gravity only; remove residual yaw/tilt by fitting a rotation (Kabsch) on positions
e = est[:, 1:4]; gl = g - pg0
H = (e - e.mean(0)).T @ (gl - gl.mean(0)); U, S, Vt = np.linalg.svd(H); R = Vt.T @ U.T
if np.linalg.det(R) < 0: Vt[-1] *= -1; R = Vt.T @ U.T
ea = (R @ (e - e.mean(0)).T).T + gl.mean(0)
err = np.linalg.norm(ea - gl, axis=1); L = np.sum(np.linalg.norm(np.diff(gl, axis=0), axis=1))
print(f"samples {len(e)}, path length {L:.1f} m | ATE rmse {np.sqrt(np.mean(err**2)):.3f} m, max {err.max():.3f} m, final drift {err[-1]:.3f} m ({100*err[-1]/L:.2f}% of path)")
# raw (unaligned) end-to-end error in the SLAM frame, for a no-alignment-trick number
print(f"est end-to-end displacement {np.linalg.norm(e[-1]-e[0]):.2f} m vs gt {np.linalg.norm(gl[-1]-gl[0]):.2f} m; z drift {e[-1,2]-e[0,2]:+.3f} m")
fig, ax = plt.subplots(1, 2, figsize=(15, 6))
ax[0].plot(gl[:, 0], gl[:, 1], "g-", label="ground truth"); ax[0].plot(ea[:, 0], ea[:, 1], "r--", label="FAST-LIO (aligned)"); ax[0].set_aspect("equal"); ax[0].legend(); ax[0].set_title("trajectory (sensor-start frame)")
if len(cloud):
    P = cloud * 0.05; P = (R @ P.T).T - R @ e.mean(0) + gl.mean(0); m = (P[:, 2] > 0.1) & (P[:, 2] < 1.4)
    ax[1].scatter(P[m, 0], P[m, 1], s=0.2, c="k"); ax[1].plot(gl[:, 0], gl[:, 1], "g-", lw=0.8); ax[1].set_aspect("equal"); ax[1].set_title("FAST-LIO registered cloud (z 0.1-1.4 m)")
fig.tight_layout(); fig.savefig(sys.argv[2], dpi=80)
