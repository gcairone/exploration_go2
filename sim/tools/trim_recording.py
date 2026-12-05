#!/usr/bin/env python3
"""Cut a record_run.py recording at TMAX seconds. usage: trim_recording.py IN.npz TMAX OUT.npz"""
import sys, numpy as np
d = np.load(sys.argv[1]); tmax = float(sys.argv[2]); k = int((d["t"] <= tmax).sum()); fo = np.r_[0, np.cumsum(d["front_n"])]; m = d["vox_t"] <= tmax
np.savez_compressed(sys.argv[3], t=d["t"][:k], pose=d["pose"][:k], grids=d["grids"][:k], ginfo=d["ginfo"], front=d["front"][:fo[k]], front_n=d["front_n"][:k],
                    vox=d["vox"][m], vox_t=d["vox_t"][m], vox_size=d["vox_size"], nvox=d["nvox"][:k])
print(f"kept {k} snapshots, {m.sum()} voxels")
