"""Box/cylinder worlds for exploration tests (rooms, angled corridors, pillars, barriers, furniture volumes, per-room ceilings).
A world is a JSON spec: {"name", "size": [W, H], "start": [x, y, yaw], "wall_h", "geoms": [...]} in metres, world frame,
x right, y up, floor z = 0 (planar). Geom: {"t": "box", "c": [x, y, z], "h": [hx, hy, hz], "yaw": rad, "k": kind}
or {"t": "cyl", "c": [x, y, z], "r": r, "hz": hz, "k": kind}; kind in wall | pillar | barrier | furniture | ceiling.
Used by the simulator (spec_edit), the exploration evaluator (traversable) and the recording check (solid3d)."""
import json, math
import numpy as np

KIND_RGBA = {"wall": [0.75, 0.72, 0.65, 1], "pillar": [0.6, 0.6, 0.65, 1], "barrier": [0.9, 0.55, 0.1, 1],
             "furniture": [0.45, 0.3, 0.2, 1], "ceiling": [0.9, 0.9, 0.9, 1]}
BAND = (0.15, 0.9)     # obstacle band of the 2D projector (m above the floor): what Nav2 sees as an obstacle


def load(path):
    return json.load(open(path))


# ---------------------------------------------------------------- building blocks (used by make_worlds.py)
class Builder:
    def __init__(self, name, W, H, wall_h=3.0, t=0.15):
        self.s = dict(name=name, size=[W, H], wall_h=wall_h, geoms=[], rooms=[]); self.t = t; self.h = wall_h
        for a, b in [((0, 0), (W, 0)), ((W, 0), (W, H)), ((W, H), (0, H)), ((0, H), (0, 0))]:
            self.wall(a, b, t=0.2)

    def box(self, c, size, z0=0.0, z1=None, yaw=0.0, k="furniture"):
        z1 = self.h if z1 is None else z1
        self.s["geoms"].append(dict(t="box", c=[float(c[0]), float(c[1]), (z0 + z1) / 2], h=[size[0] / 2, size[1] / 2, (z1 - z0) / 2], yaw=float(yaw), k=k))

    def cyl(self, c, r, z1, k="pillar"):
        self.s["geoms"].append(dict(t="cyl", c=[float(c[0]), float(c[1]), z1 / 2], r=r, hz=z1 / 2, k=k))

    def wall(self, a, b, doors=(), door_w=1.2, t=None, z1=None, k="wall"):
        """Straight wall a->b (centre line), extended by t/2 at both ends so corners close; doors = centres (m from a)."""
        t = self.t if t is None else t; a, b = np.array(a, float), np.array(b, float); L = np.linalg.norm(b - a); u = (b - a) / L
        starts = [-t / 2] + [d + door_w / 2 for d in sorted(doors)]; ends = [d - door_w / 2 for d in sorted(doors)] + [L + t / 2]
        for s0, s1 in zip(starts, ends):
            if s1 - s0 < 0.05: continue
            self.box(a + u * (s0 + s1) / 2, (s1 - s0, t), 0, z1, math.atan2(u[1], u[0]), k)

    def poly(self, pts, doors=(), **kw):
        """Polyline wall; doors = list of (segment index, centre m from the segment start)."""
        for i in range(len(pts) - 1):
            self.wall(pts[i], pts[i + 1], [d for j, d in doors if j == i], **kw)

    def ceiling(self, c, size, h, yaw=0.0, name=""):
        self.box(c, size, h, h + 0.1, yaw, "ceiling"); self.s["rooms"].append(dict(name=name, c=list(c), size=list(size), yaw=yaw, ceiling=h))

    def open_top(self, c, size, name=""):
        self.s["rooms"].append(dict(name=name, c=list(c), size=list(size), yaw=0.0, ceiling=None))

    def save(self, path, start):
        self.s["start"] = list(start); json.dump(self.s, open(path, "w"), indent=0); return self.s


# ---------------------------------------------------------------- MuJoCo
def spec_edit(spec):
    import mujoco
    def edit(ms):
        for i, g in enumerate(spec["geoms"]):
            if g["t"] == "box":
                q = [math.cos(g["yaw"] / 2), 0, 0, math.sin(g["yaw"] / 2)]
                geom = ms.worldbody.add_geom(name=f"{g['k']}_{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=g["h"], pos=g["c"], quat=q,
                                             rgba=KIND_RGBA[g["k"]], group=1)
            else:
                geom = ms.worldbody.add_geom(name=f"{g['k']}_{i}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[g["r"], g["hz"], 0], pos=g["c"],
                                             rgba=KIND_RGBA[g["k"]], group=1)
            geom.contype = 1; geom.conaffinity = 1
    return edit


# ---------------------------------------------------------------- rasters
def _inside(g, X, Y):
    if g["t"] == "cyl":
        return (X - g["c"][0]) ** 2 + (Y - g["c"][1]) ** 2 <= g["r"] ** 2
    c, s = math.cos(g["yaw"]), math.sin(g["yaw"]); dx, dy = X - g["c"][0], Y - g["c"][1]
    return (np.abs(dx * c + dy * s) <= g["h"][0]) & (np.abs(-dx * s + dy * c) <= g["h"][1])


def _zr(g):
    hz = g["hz"] if g["t"] == "cyl" else g["h"][2]; return g["c"][2] - hz, g["c"][2] + hz


def footprint(spec, x0, y0, nx, ny, res, band=BAND):
    """Obstacles intersecting the projector band, on cell centres x0 + (i+0.5) res (bool [ny, nx]); outside the world = obstacle."""
    xs = x0 + (np.arange(nx) + 0.5) * res; ys = y0 + (np.arange(ny) + 0.5) * res; X, Y = np.meshgrid(xs, ys)
    W, H = spec["size"]; occ = (X < 0) | (X > W) | (Y < 0) | (Y > H)
    for g in spec["geoms"]:
        z0, z1 = _zr(g)
        if z1 < band[0] or z0 > band[1]: continue
        occ |= _inside(g, X, Y)
    return occ


def traversable(spec, x0, y0, nx, ny, res, clear=0.3):
    """Ground truth for coverage: cells >= `clear` from every obstacle, connected to the start (same clearance)."""
    from scipy.ndimage import distance_transform_edt, label
    occ = footprint(spec, x0, y0, nx, ny, res); d = distance_transform_edt(~occ) * res; lab, _ = label(d >= clear)
    sx, sy = spec["start"][:2]; i, j = int((sy - y0) / res), int((sx - x0) / res)
    return lab == lab[i, j], d


def margins(spec, res=0.05):
    """Area that is free (clearance >= 0.3 m) but reachable only through passages narrower than 0.9 m (no good margin)."""
    from scipy.ndimage import distance_transform_edt, label, binary_dilation
    W, H = spec["size"]; nx, ny = int(W / res) + 1, int(H / res) + 1
    zone, d = traversable(spec, 0, 0, nx, ny, res); lab, _ = label(d >= 0.45)
    sx, sy = spec["start"][:2]; wide = lab == lab[int(sy / res), int(sx / res)]
    good = binary_dilation(wide, iterations=int(0.25 / res) + 1) & zone           # 0.25 > 0.15 * sqrt(2): room corners are not pockets
    return zone, zone & ~good, d


def solid3d(spec, x0, y0, z0, nx, ny, nz, res):
    """Solid occupancy [nz, ny, nx] (floor = z < 0 included) for distance-to-surface checks."""
    zs = z0 + (np.arange(nz) + 0.5) * res; out = np.zeros((nz, ny, nx), bool); out[zs < 0] = True
    xs = x0 + (np.arange(nx) + 0.5) * res; ys = y0 + (np.arange(ny) + 0.5) * res; X, Y = np.meshgrid(xs, ys)
    for g in spec["geoms"]:
        m2 = _inside(g, X, Y)
        if not m2.any(): continue
        a, b = _zr(g); kz = (zs >= a) & (zs <= b); out[kz] |= m2
    return out
