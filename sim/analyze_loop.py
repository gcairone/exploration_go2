#!/usr/bin/env python3
"""Drift of FAST-LIO (no loop closure) when the robot returns to the same place.
usage: analyze_loop.py run.npz route.json out.png     (est frame = sensor start frame, yaw 0 -> est = gt - gt[0] if there were no drift)"""
import sys, json, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
d = np.load(sys.argv[1]); route = json.load(open(sys.argv[2])); gt, est, wpt = d["gt"], d["est"], d["wp_t"]
g0 = gt[0, 1:4]
ix = np.searchsorted(est[:, 0], gt[:, 0]).clip(0, len(est) - 1)           # nearest estimate in time
E = est[ix, 1:4]; G = gt[:, 1:4] - g0
err = E - G; e_xy = np.hypot(err[:, 0], err[:, 1])
dist = np.r_[0, np.cumsum(np.hypot(*np.diff(G[:, :2], axis=0).T))]
print(f"GT path length {dist[-1]:.0f} m, duration {gt[-1, 0] - gt[0, 0]:.0f} s")
print(f"un-aligned position error over the run: rms {np.sqrt((e_xy**2).mean()):.3f} m, max {e_xy.max():.3f} m;  z: max |dz| {np.abs(err[:, 2]).max():.3f} m")
print("closures (robot back at the start area; FAST-LIO has no loop closure, so this is the map inconsistency a loop closure would have to remove):")
for k, wi in enumerate(route["closures"]):
    if wi >= len(wpt): print(f"  closure {k+1}: not reached"); continue
    j = np.searchsorted(gt[:, 0], wpt[wi]).clip(0, len(gt) - 1)
    print(f"  closure {k+1} @ {dist[j]:5.0f} m travelled: error {e_xy[j]:.3f} m ({100*e_xy[j]/max(dist[j],1e-6):.2f} % of distance), dz {err[j, 2]:+.3f} m")
yaw = lambda q: np.arctan2(2*(q[:, 0]*q[:, 3]+q[:, 1]*q[:, 2]), 1-2*(q[:, 2]**2+q[:, 3]**2))
dyaw = np.degrees((yaw(est[ix, 4:8]) - yaw(gt[:, 4:8]) + np.pi) % (2*np.pi) - np.pi); dyaw -= dyaw[0]
print(f"yaw error: final {dyaw[-1]:+.2f} deg, max |.| {np.abs(dyaw).max():.2f} deg")
fig, ax = plt.subplots(1, 3, figsize=(17, 5))
ax[0].plot(G[:, 0], G[:, 1], "g-", lw=1, label="ground truth"); ax[0].plot(E[:, 0], E[:, 1], "r-", lw=0.8, label="FAST-LIO"); ax[0].set_aspect("equal"); ax[0].legend(); ax[0].set_title("trajectory (map frame)")
ax[1].plot(dist, e_xy, label="xy error"); ax[1].plot(dist, np.abs(err[:, 2]), label="|z error|"); ax[1].set_xlabel("distance travelled [m]"); ax[1].set_ylabel("m"); ax[1].legend(); ax[1].set_title("drift")
for k, wi in enumerate(route["closures"]):
    if wi < len(wpt): ax[1].axvline(dist[np.searchsorted(gt[:, 0], wpt[wi]).clip(0, len(gt) - 1)], color="k", ls=":", lw=0.8)
ax[2].plot(dist, dyaw); ax[2].set_xlabel("distance travelled [m]"); ax[2].set_title("yaw error [deg]")
fig.tight_layout(); fig.savefig(sys.argv[3], dpi=80); print("saved", sys.argv[3])
