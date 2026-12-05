#!/usr/bin/env python3
"""Writes the three exploration worlds (26 x 18 m, same outer rectangle as mazes/ring.txt) to worlds/*.json and a top view
to media/worlds.png, and checks the margins: every free cell must be reachable through passages >= 0.9 m wide.
  offices    : angled corridor, offices, nested small rooms, open space with desks and pillars, meeting room, storage
  warehouse  : hall with shelving rows, pillar grid, barriers (one angled), pallets; diagonal office corridor with small rooms
  apartments : two flats (living, kitchen, bedrooms, bathrooms, chamfered corner) around an open courtyard; crooked corridor
Ceilings at 2.3-3.0 m per room, some rooms (and the courtyard / half the hall) without one. Walls 3.0 m, doors 1.5 m, floor flat.
usage: make_worlds.py [--no-plot]"""
import sys, pathlib, math, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "core")); from worlds import Builder, margins   # noqa: E402
OUT = pathlib.Path(__file__).parents[1] / "worlds"; OUT.mkdir(exist_ok=True)


def offsets(center, w):
    """Left/right boundary polylines of a corridor of width w around a centre polyline (mitred joints)."""
    c = np.array(center, float); res = []
    for side in (1, -1):
        lines = []
        for a, b in zip(c[:-1], c[1:]):
            u = (b - a) / np.linalg.norm(b - a); n = np.array([-u[1], u[0]]) * side * w / 2; lines.append((a + n, b + n, u))
        pts = [lines[0][0]]
        for (a0, _, u0), (a1, _, u1) in zip(lines[:-1], lines[1:]):
            A = np.array([u0, -u1]).T; t = np.linalg.solve(A, a1 - a0); pts.append(a0 + u0 * t[0])
        pts.append(lines[-1][1]); res.append([tuple(np.round(p, 3)) for p in pts])
    return res


def offices():
    b = Builder("offices", 26, 18)
    L = [(0, 7), (9, 7), (14, 8.5), (26, 8.5)]; U = [(0, 9), (9, 9), (14, 10.5), (26, 10.5)]; dg = math.hypot(5, 1.5) / 2
    b.poly(L, doors=[(0, 2.25), (0, 6.75), (1, dg), (2, 3), (2, 9)]); b.poly(U, doors=[(0, 2.5), (0, 7), (1, dg), (2, 3), (2, 9)])
    for x, y1 in [(4.5, 7), (9, 7), (14, 8.5), (20, 8.5)]: b.wall((x, 0), (x, y1))
    for x, y0 in [(9, 9), (14, 10.5), (20, 10.5)]: b.wall((x, y0), (x, 18))
    b.wall((0, 3.5), (4.5, 3.5), doors=[2.25]); b.wall((14, 14.25), (20, 14.25), doors=[1.5])
    # open space (north-west): desk clusters, pillars, cabinets, a free-standing partition
    b.box((2.8, 13.5), (1.4, 2.8), 0, 0.75); b.box((6.2, 13.5), (1.4, 2.8), 0, 0.75)
    b.box((4.5, 11.0), (0.4, 0.4), k="pillar"); b.box((4.5, 16.0), (0.4, 0.4), k="pillar")
    b.box((2.0, 17.65), (2.0, 0.5), 0, 1.9); b.box((6.5, 16.3), (2.0, 0.1), 0, 1.2, k="barrier")
    b.box((13.625, 15.5), (0.6, 3.0), 0, 0.9); b.box((11.0, 15.0), (1.0, 1.0), 0, 0.75)            # kitchenette
    b.cyl((11.5, 3.5), 0.25, 3.0)                                                                       # trapezoid room, round pillar
    b.box((17, 4.2), (3.0, 1.2), 0, 0.75)                                                               # meeting table
    b.box((25.625, 4.0), (0.55, 5.0), 0, 2.2); b.box((22.5, 3.5), (0.5, 4.0), 0, 2.2)                 # storage shelving
    b.box((19.475, 13.175), (0.9, 2.0), 0, 0.8); b.box((17, 17.55), (1.6, 0.7), 0, 0.75)               # small rooms: sofa, desk
    b.box((22.75, 16.0), (2.5, 0.3), 0, 1.0, k="barrier"); b.cyl((23.5, 13.2), 0.2, 3.0); b.box((24.0, 12.2), (0.8, 0.8), 0, 0.8)
    b.ceiling((4.5, 8), (9, 2), 2.5, name="corridor"); b.ceiling((11.5, 8.75), (2 * dg, 2.0), 2.5, math.atan2(1.5, 5)); b.ceiling((20, 9.5), (12, 2), 2.5)
    b.ceiling((2.25, 5.25), (4.5, 3.5), 2.7, name="small office"); b.ceiling((2.25, 1.75), (4.5, 3.5), 2.4, name="inner room")
    b.ceiling((6.75, 3.5), (4.5, 7), 2.7, name="office"); b.open_top((11.5, 3.7), (5, 7), name="no ceiling")
    b.ceiling((17, 4.25), (6, 8.5), 2.8, name="meeting"); b.ceiling((23, 4.25), (6, 8.5), 3.0, name="storage")
    b.ceiling((4.5, 13.5), (9, 9), 3.0, name="open space"); b.ceiling((11.5, 14.25), (5, 7.5), 2.4, name="kitchen")
    b.ceiling((17, 12.375), (6, 3.75), 2.6, name="room"); b.ceiling((17, 16.125), (6, 3.75), 2.3, name="inner room")
    b.open_top((23, 14.25), (6, 7.5), name="no ceiling")
    return b.save(OUT / "offices.json", (1.5, 8.0, 0.0))


def warehouse():
    b = Builder("warehouse", 26, 18)
    b.wall((16, 0), (16, 18), doors=[2.5, 15])
    for x in (4, 8, 12):
        for y in (6, 12): b.box((x, y), (0.5, 0.5), k="pillar")
    for c, s in [((3.3, 17.45), (6.4, 0.9)), ((4.3, 14.5), (5.4, 0.9)), ((12.7, 17.45), (6.4, 0.9)), ((11.7, 14.5), (5.4, 0.9))]:
        b.box(c, s, 0, 2.2)                                                                             # shelving rows
    b.box((4.5, 4.5), (5.0, 0.4), 0, 0.8, k="barrier"); b.box((11, 9.25), (math.hypot(4, 1.5), 0.4), 0, 0.8, math.atan2(1.5, 4), k="barrier")
    b.box((3, 2), (1.2, 1.0), 0, 1.2); b.box((5.5, 2), (1.2, 1.0), 0, 1.2); b.box((12, 3), (2.2, 1.2), 0, 2.0)   # pallets, machine
    b.ceiling((4, 9), (8, 18), 3.0, name="hall (roofed half)"); b.open_top((12, 9), (8, 18), name="hall, no roof")
    C = [(16, 2.5), (18.5, 2.5), (23, 12), (23, 18)]; Lb, Rb = offsets(C, 1.8)                     # diagonal office corridor
    lenL = math.dist(Lb[1], Lb[2]); lenR = math.dist(Rb[1], Rb[2])
    b.poly(Lb, doors=[(1, 2.8), (1, 7.5), (2, 3.5)]); b.poly(Rb, doors=[(1, 2.5), (1, 8.0), (2, 3.0)])
    ylx = lambda P, y: P[1][0] + (P[2][0] - P[1][0]) * (y - P[1][1]) / (P[2][1] - P[1][1])        # x of the diagonal at height y
    b.wall((ylx(Rb, 7), 7), (26, 7)); b.wall(Rb[2], (26, Rb[2][1]))
    b.wall((16, 9), (ylx(Lb, 9), 9)); b.wall((16, 13.5), (Lb[2][0], 13.5), doors=[3])
    b.box((19, 16), (1.8, 0.9), 0, 0.75); b.box((16.275, 11.2), (0.4, 1.6), 0, 1.9); b.box((25.55, 9.4), (0.7, 1.4), 0, 0.75)
    b.box((23, 0.35), (4, 0.5), 0, 2.0); b.box((16.475, 6.5), (0.8, 0.8), 0, 0.9)
    seg = lambda a, c_: ((a[0] + c_[0]) / 2, (a[1] + c_[1]) / 2)
    b.ceiling(seg(C[0], C[1]), (2.5, 1.8), 2.6, name="corridor"); b.ceiling(seg(C[1], C[2]), (math.dist(C[1], C[2]), 1.8), 2.6, math.atan2(9.5, 4.5))
    b.ceiling(seg(C[2], C[3]), (1.8, 6), 2.6); b.ceiling((17.2, 6.2), (2.4, 5.6), 2.4, name="small room")
    b.ceiling((19.05, 11.25), (6.1, 4.5), 2.8, name="office"); b.ceiling((19.05, 15.75), (6.1, 4.5), 2.8, name="office")
    b.ceiling((23.8, 3.5), (4.4, 7), 2.4, name="store"); b.open_top((24.5, 9.4), (3, 4.4), name="no ceiling")
    b.ceiling((24.95, 14.9), (2.1, 6.2), 2.4, name="small room")
    return b.save(OUT / "warehouse.json", (2.0, 9.5, 0.0))


def apartments():
    b = Builder("apartments", 26, 18)
    b.wall((10, 0), (10, 18), doors=[2.5, 7, 15]); b.wall((16, 0), (16, 8.5), doors=[3.5]); b.wall((16, 10.2), (16, 18))
    b.wall((6, 0), (6, 18), doors=[2.5, 6, 8, 15.5]); b.wall((0, 7), (6, 7), doors=[3]); b.wall((0, 13), (6, 13), doors=[3])
    b.wall((6, 5), (10, 5), doors=[2]); b.wall((6, 9), (10, 9), doors=[2]); b.wall((6, 12), (10, 12)); b.wall((0, 16), (2, 18))   # chamfered corner
    b.box((0.55, 3.5), (0.9, 2.2), 0, 0.8); b.box((3.5, 3.5), (1.6, 0.9), 0, 0.75); b.box((3.5, 0.35), (1.8, 0.5), 0, 0.6)          # living
    b.box((8, 0.4), (3.8, 0.6), 0, 0.9); b.box((8, 2.8), (1.2, 0.7), 0, 0.9)                                                         # kitchen
    b.box((1.1, 9.8), (2.0, 1.6), 0, 0.55); b.box((4.5, 12.625), (1.8, 0.6), 0, 2.0)                                                 # bedroom
    b.box((9.075, 11.55), (1.7, 0.75), 0, 0.55); b.box((6.35, 10.5), (0.5, 0.6), 0, 0.85)                                           # bathroom
    b.box((3.5, 17.1), (1.4, 1.6), 0, 0.55); b.box((8, 17.55), (1.6, 0.7), 0, 0.75); b.box((6.3, 13.2), (0.45, 1.6), 0, 2.0)          # bedroom 2, study
    for y in (3, 9, 15): b.cyl((13, y), 0.45, 0.9, k="furniture")                                                                    # courtyard planters
    b.box((10.325, 11), (0.5, 1.6), 0, 0.5); b.box((15.675, 13.5), (0.5, 1.6), 0, 0.5)                                               # low benches
    L = [(16, 8.5), (19, 8.5), (22, 9.7), (26, 9.7)]; U = [(16, 10.2), (19, 10.2), (22, 11.4), (26, 11.4)]
    b.poly(L, doors=[(0, 1.5)]); b.poly(U, doors=[(0, 1.5), (1, 2.0), (2, 2.5)])
    b.wall((19.5, 10.4), (19.5, 18)); b.wall((23, 11.4), (23, 18)); b.wall((16, 14), (19.5, 14), doors=[1.75])
    b.box((23.5, 6.0), (3.0, 0.6), 0, 0.9, 0.35); b.box((19.5, 4.5), (1.6, 1.0), 0, 0.75); b.box((23.5, 0.55), (2.2, 0.9), 0, 0.8)
    b.cyl((21.5, 2.5), 0.2, 3.0)
    b.box((16.425, 12.2), (0.7, 1.4), 0, 0.75); b.box((17.8, 16.5), (0.8, 0.8), 0, 0.8); b.box((22.325, 17.0), (1.2, 1.8), 0, 0.55)
    b.box((25.4, 17.4), (1.0, 1.0), 0, 2.0); b.box((25.65, 14), (0.5, 0.6), 0, 0.85)
    for c, s, h, n in [((3, 3.5), (6, 7), 3.0, "living"), ((8, 2.5), (4, 5), 2.7, "kitchen"), ((8, 7), (4, 4), 2.4, "hall"), ((3, 10), (6, 6), 2.7, "bedroom"),
                       ((8, 10.5), (4, 3), 2.3, "bath"), ((3, 15.5), (6, 5), 2.7, "bedroom"), ((8, 15), (4, 6), 2.6, "study"),
                       ((21, 4.25), (10, 8.5), 3.0, "living"), ((17.5, 9.35), (3, 1.7), 2.4, "corridor"), ((24, 10.55), (4, 1.7), 2.4, ""),
                       ((17.75, 12.2), (3.5, 3.6), 2.6, "room"), ((21.25, 14.7), (3.5, 6.6), 2.7, "bedroom"), ((24.5, 14.7), (3, 6.6), 2.4, "bath")]:
        b.ceiling(c, s, h, name=n)
    b.ceiling((20.5, 9.95), (math.hypot(3, 1.2), 1.7), 2.4, math.atan2(1.2, 3))
    b.open_top((13, 9), (6, 18), name="courtyard"); b.open_top((17.75, 16), (3.5, 4), name="no ceiling")
    return b.save(OUT / "apartments.json", (3.0, 5.8, 0.0))


def plot(specs, path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    fig, axs = plt.subplots(1, len(specs), figsize=(7.2 * len(specs), 5.6))
    col = dict(wall="#555", pillar="#2a6", barrier="#e80", furniture="#a63")
    for ax, s in zip(axs, specs):
        zone, pockets, _ = margins(s); r = 0.05
        for room in s["rooms"]:
            c, (w, h), a = room["c"], room["size"], room["yaw"]
            R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]); p = (np.array([[-w, -h], [w, -h], [w, h], [-w, h]]) / 2) @ R.T + c
            ch = room["ceiling"]; fc = (0.55, 0.75, 1.0, 0.15 + 0.5 * (3.0 - ch) / 0.7) if ch else (1, 1, 0.6, 0.6)
            ax.add_patch(Polygon(p, closed=True, fc=fc, ec="none", zorder=0))
            ax.text(c[0], c[1], f"{room['name']}\n{'%.1f m' % ch if ch else 'open'}" if room["name"] else (f"{ch:.1f}" if ch else ""), fontsize=6, ha="center", va="center", color="#335", zorder=5)
        ax.imshow(np.ma.masked_where(~pockets, pockets), origin="lower", extent=[0, s["size"][0], 0, s["size"][1]], cmap="autumn", zorder=4)
        for g in s["geoms"]:
            if g["k"] == "ceiling": continue
            if g["t"] == "cyl": ax.add_patch(Circle(g["c"][:2], g["r"], fc=col[g["k"]], zorder=2)); continue
            a = g["yaw"]; R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]); hx, hy = g["h"][:2]
            ax.add_patch(Polygon(np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]) @ R.T + g["c"][:2], closed=True, fc=col[g["k"]], ec="none", zorder=2))
        x, y, yaw = s["start"]; ax.plot(x, y, "ro", ms=8, zorder=6)
        ax.set_xlim(-0.5, s["size"][0] + 0.5); ax.set_ylim(-0.5, s["size"][1] + 0.5); ax.set_aspect("equal")
        ng = sum(g["k"] != "ceiling" for g in s["geoms"])
        ax.set_title(f"{s['name']}: {ng} obstacle boxes, free area {zone.sum() * r * r:.0f} m2, narrow-only {pockets.sum() * r * r:.2f} m2", fontsize=10)
    fig.suptitle("walls grey, pillars green, barriers orange, furniture brown; blue = ceiling (darker = lower), yellow = no ceiling; red dot = start", fontsize=10)
    fig.tight_layout(); fig.savefig(path, dpi=110); print("wrote", path)


if __name__ == "__main__":
    specs = [offices(), warehouse(), apartments()]
    for s in specs:
        zone, pockets, d = margins(s); print(f"{s['name']}: {len(s['geoms'])} geoms, free (>= 0.3 m from obstacles, connected) {zone.sum() * 0.0025:.1f} m2, reachable only through < 0.9 m: {pockets.sum() * 0.0025:.2f} m2")
    if "--no-plot" not in sys.argv: plot(specs, pathlib.Path(__file__).parents[1] / "media" / "worlds.png")
