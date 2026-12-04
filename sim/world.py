"""MuJoCo worlds for exploration tests. Maze format = share/maze_creator/maze.txt ('#' wall, '.' free),
same geometry as maze_creator.py (0.5 m cells, 1.5 m walls, x = col*0.5, y = -row*0.5)."""
import numpy as np
import mujoco

CELL, WALL_H = 0.5, 1.5   # defaults of maze_creator.py (Gazebo, 2D lidar)


def read_maze(path_or_text):
    text = open(path_or_text).read() if "\n" not in str(path_or_text) else path_or_text
    return [r.rstrip() for r in text.strip().splitlines()]


def cell_xy(row, col):
    return col * CELL, -row * CELL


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
        for r, line in enumerate(rows):
            for c, ch in enumerate(line):
                if ch == "#":
                    x, y = cell_xy(r, c)
                    g = spec.worldbody.add_geom(name=f"wall_{r}_{c}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                                size=[CELL / 2, CELL / 2, wall_h / 2], pos=[x, y, wall_h / 2],
                                                rgba=[0.75, 0.72, 0.65, 1], group=1)
                    g.contype = 1; g.conaffinity = 1
    return edit


def compose(*edits):
    def edit(spec):
        for e in edits:
            if e is not None:
                e(spec)
    return edit
