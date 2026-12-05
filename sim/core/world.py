"""MuJoCo worlds for exploration tests. Maze format = sim/mazes/maze.txt ('#' wall, '.' free),
same geometry as the Gazebo maze generator of the original setup (0.5 m cells, x = col*0.5, y = -row*0.5). Box worlds with rooms: worlds.py."""
import numpy as np
import mujoco

CELL, WALL_H = 0.5, 1.5   # cell size and wall height of the original Gazebo generator


def read_maze(path_or_text):
    text = open(path_or_text).read() if "\n" not in str(path_or_text) else path_or_text
    return [r.rstrip() for r in text.strip().splitlines()]


def cell_xy(row, col):
    return col * CELL, -row * CELL


def merge_walls(rows):
    """Greedy rectangle cover of the '#' cells -> [(r0, c0, r1, c1)] inclusive."""
    nr, nc = len(rows), max(len(r) for r in rows); used = np.zeros((nr, nc), bool)
    wall = np.array([[c < len(rows[r]) and rows[r][c] == "#" for c in range(nc)] for r in range(nr)])
    out = []
    for r in range(nr):
        for c in range(nc):
            if not wall[r, c] or used[r, c]: continue
            c1 = c
            while c1 + 1 < nc and wall[r, c1 + 1] and not used[r, c1 + 1]: c1 += 1
            r1 = r
            while r1 + 1 < nr and wall[r1 + 1, c:c1 + 1].all() and not used[r1 + 1, c:c1 + 1].any(): r1 += 1
            used[r:r1 + 1, c:c1 + 1] = True; out.append((r, c, r1, c1))
    return out


def free_cells(rows):
    return [(r, c) for r, line in enumerate(rows) for c, ch in enumerate(line) if ch != "#"]


def maze_edit(rows, wall_h=WALL_H, ceiling=False):
    """spec_edit adding a wall box per '#' cell (geom group 1: visible to the lidar).
    ceiling=True closes the maze with a slab at wall_h (an indoor space: the Mid-360 sees up to +52 deg, and
    without it the floor is barely visible, so a lidar-inertial SLAM cannot observe z)."""
    def edit(spec):
        if ceiling:
            nr, nc = len(rows), max(len(r) for r in rows)
            g = spec.worldbody.add_geom(name="ceiling", type=mujoco.mjtGeom.mjGEOM_BOX,
                                        size=[nc * CELL / 2, nr * CELL / 2, 0.05],
                                        pos=[(nc - 1) * CELL / 2, -(nr - 1) * CELL / 2, wall_h + 0.05],
                                        rgba=[0.9, 0.9, 0.9, 1], group=1)
            g.contype = 1; g.conaffinity = 1
        for k, (r0, c0, r1, c1) in enumerate(merge_walls(rows)):     # one box per merged rectangle: ray casting cost ~ number of geoms
            x0, y0 = cell_xy(r0, c0); x1, y1 = cell_xy(r1, c1)
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            g = spec.worldbody.add_geom(name=f"wall_{k}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                        size=[(c1 - c0 + 1) * CELL / 2, (r1 - r0 + 1) * CELL / 2, wall_h / 2], pos=[cx, cy, wall_h / 2],
                                        rgba=[0.75, 0.72, 0.65, 1], group=1)
            g.contype = 1; g.conaffinity = 1
    return edit


def compose(*edits):
    def edit(spec):
        for e in edits:
            if e is not None:
                e(spec)
    return edit
