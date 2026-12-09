#!/usr/bin/env python3
"""Front-view render of the skin with carbon weave and the joint/piece layout."""
import sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly
from shapely.geometry import box
from shapely.ops import unary_union
import make_skin as ms

bed = [float(v) for v in sys.argv[1:3]] if len(sys.argv) >= 3 else [350, 350]
cellsz = 4.0
skin = ms.outline().difference(unary_union(ms.opening_polys()))
xcuts, ycuts = ms.layout(*bed, 3)
xs = [-10] + xcuts + [ms.W_TOP + 10]; ys = [-10] + ycuts + [ms.H + 10]

fig, ax = plt.subplots(figsize=(20, 5.2), dpi=110)
fig.patch.set_facecolor("#e9e6e0"); ax.set_facecolor("#e9e6e0")

def draw(g, **kw):
    for p in ms.polys_of(g):
        ax.add_patch(MPoly(np.asarray(p.exterior.coords), closed=True, **kw))
        for r in p.interiors:
            ax.add_patch(MPoly(np.asarray(r.coords), closed=True, fc="#e9e6e0", ec="none"))

draw(skin, fc="#121212", ec="none")
weave = ms.twill(skin.bounds, cellsz).intersection(skin)
# give the B tows a diagonal sheen, like light raking across real carbon
for p in ms.polys_of(weave):
    cx, cy = p.centroid.x, p.centroid.y
    s = 0.5 + 0.5 * np.sin((cx * 0.6 + cy) / 160.0)
    g = 0.17 + 0.17 * s
    ax.add_patch(MPoly(np.asarray(p.exterior.coords), closed=True, fc=(g, g, g * 1.04), ec="none"))
# piece joints
for x in xcuts:
    seg = skin.intersection(box(x - 0.6, -1, x + 0.6, ms.H + 1))
    draw(seg, fc="#d9472b", ec="none")
for y in ycuts:
    draw(skin.intersection(box(-1, y - 0.6, ms.W_TOP + 1, y + 0.6)), fc="#d9472b", ec="none")
rows = len(ys) - 1
for r in range(rows):
    for c in range(len(xs) - 1):
        reg = skin.intersection(box(xs[c], ys[r], xs[c + 1], ys[r + 1]))
        if reg.is_empty: continue
        big = max(ms.polys_of(reg), key=lambda p: p.area)
        # label on the rail (top or bottom) part of the piece
        y = ms.H - 15 if r == rows - 1 else 15
        xmin, _, xmax, _ = big.bounds
        x = (max(xmin, ms.NOTCH_W if y == 15 else 0) + xmax) / 2
        ax.text(x, y, f"R{rows - r}C{c + 1}", color="white", ha="center", va="center", fontsize=9,
                fontweight="bold", bbox=dict(fc="#d9472b", ec="none", pad=1.5))
for (x, w) in ms.OPENINGS:
    ax.text(x + w / 2, ms.H / 2, f"opening\n{w:.0f} x {ms.OPEN_Y1 - ms.OPEN_Y0:.0f}",
            ha="center", va="center", color="#555", fontsize=10)
ax.set_xlim(-15, ms.W_TOP + 15); ax.set_ylim(-15, ms.H + 15); ax.set_aspect("equal"); ax.axis("off")
ax.set_title(f"Backplate skin, front view  |  1365 x 280 mm  |  2/2 twill, {cellsz:.0f} mm tows  |  "
             f"red = joints between printed pieces ({bed[0]:.0f}x{bed[1]:.0f} bed)", fontsize=12)
plt.tight_layout()
plt.savefig("preview_front.png", facecolor=fig.get_facecolor())

# close-up of the weave
fig, ax = plt.subplots(figsize=(6, 6), dpi=110)
ax.set_facecolor("#e9e6e0")
z = box(420, 160, 540, 280)
draw(skin.intersection(z), fc="#121212", ec="none")
for p in ms.polys_of(ms.twill(z.bounds, cellsz).intersection(skin).intersection(z)):
    cx, cy = p.centroid.x, p.centroid.y
    g = 0.2 + 0.14 * (0.5 + 0.5 * np.sin((cx * 0.6 + cy) / 40.0))
    ax.add_patch(MPoly(np.asarray(p.exterior.coords), closed=True, fc=(g, g, g * 1.04), ec="none"))
ax.set_xlim(420, 540); ax.set_ylim(160, 280); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("Close-up: top of the 50 mm stile between drawers 1 and 2", fontsize=11)
plt.tight_layout(); plt.savefig("preview_closeup.png")
print("ok")
