#!/usr/bin/env python3
"""Large test maze with rectangular loops (loop-closure / drift test): 26 x 18 m, 2 m wide corridors, an outer ring and a
middle corridor (two loops), 1-cell pillars on alternating sides so a lidar SLAM is not left with featureless straight corridors.
Writes mazes/ring.txt."""
import pathlib
NR, NC, W = 36, 52, 4
g = [["#"] * NC for _ in range(NR)]
def carve(r0, r1, c0, c1):
    for r in range(r0, r1 + 1):
        for c in range(c0, c1 + 1): g[r][c] = "."
carve(1, W, 1, NC - 2); carve(NR - 1 - W, NR - 2, 1, NC - 2)          # top / bottom corridors
carve(1, NR - 2, 1, W); carve(1, NR - 2, NC - 1 - W, NC - 2)          # left / right corridors
mid = (NR - W) // 2; carve(mid, mid + W - 1, 1, NC - 2)                # middle corridor
for c in (10, 20, 30, 40): g[1][c] = "#"; g[NR - 2][c + 3] = "#"      # outer-side pillars (top, bottom)
for c in (15, 25, 35, 45 - 1): g[W][c] = "#"; g[NR - 1 - W][c - 4] = "#"   # block-side pillars
for r in (8, 14, 24, 29): g[r][1] = "#"; g[r + 2][NC - 2] = "#"       # left / right outer pillars
out = pathlib.Path(__file__).parents[1] / "mazes"; out.mkdir(exist_ok=True)
(out / "ring.txt").write_text("\n".join("".join(r) for r in g) + "\n")
