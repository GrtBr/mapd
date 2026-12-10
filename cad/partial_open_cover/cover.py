"""Partially-open cover, generated from hand sketches (front / left / right views).

Axes: X = width (left -> right), Y = depth (front face y=0 -> back y=63), Z = height.
Run:  python3 cover.py          ->  cover.stl        (solid cover)
      python3 cover.py --frame  ->  cover_frame.stl  (skeleton for test fitting:
                                     panels opened up, FRAME_W rim kept on every
                                     edge, bend and corner)
"""
import math
import sys
import numpy as np
import manifold3d as m3d
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

# ---------------- parameters (mm) ----------------
T = 2.0            # wall thickness
FRONT_H = 90.0     # vertical front face height
RISE = 40.0        # height gained by the sloped front-top (not dimensioned in sketch)
H = FRONT_H + RISE # height at the right end of the top (130)
H_LEFT = 145.0     # height at the left end; top slopes down to H at x = TOP_W
BLEND = 20.0       # zone above the front face that stretches to make the slope
SLOPE_D = 45.0     # horizontal depth of the slope
TOP_D = 18.0       # flat top depth
DEPTH = SLOPE_D + TOP_D  # 63
LIP = 20.0         # rear lip hanging down from the top
TOP_W = 430.0      # top length (left edge -> start of right slope)
BOT_W = 520.0      # overall bottom width (90 + 430)
LEFT_OPEN_H = 70.0 # left end: closed (curved corner wall) up to this height, open above
LEFT_OPEN_W = 90.0 # curved bottom-left corner runs this far along the bottom
SEG = 48           # arc resolution
FRAME_W = 10.0     # rim width left around each window in the skeleton
FRAME = "--frame" in sys.argv


def fillet_polygon(pts, radii, seg=SEG):
    """Round polygon corners. radii[i] applies to pts[i] (0 = sharp)."""
    out = []
    n = len(pts)
    for i in range(n):
        p = np.array(pts[i], float)
        r = radii[i]
        if r <= 0:
            out.append(tuple(p)); continue
        a = np.array(pts[i - 1], float); b = np.array(pts[(i + 1) % n], float)
        u = (a - p) / np.linalg.norm(a - p); v = (b - p) / np.linalg.norm(b - p)
        ang = math.acos(np.clip(np.dot(u, v), -1, 1))
        d = r / math.tan(ang / 2)
        p1 = p + u * d; p2 = p + v * d
        bis = (u + v) / np.linalg.norm(u + v)
        c = p + bis * (r / math.sin(ang / 2))
        a1 = math.atan2(*(p1 - c)[::-1]); a2 = math.atan2(*(p2 - c)[::-1])
        da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
        for k in range(seg + 1):
            t = a1 + da * k / seg
            out.append((c[0] + r * math.cos(t), c[1] + r * math.sin(t)))
    return Polygon(out)


def to_cs(poly):
    from shapely.geometry.polygon import orient
    polys = [poly] if poly.geom_type == "Polygon" else list(poly.geoms)
    polys = [orient(p, 1.0) for p in polys]
    loops = []
    for p in polys:
        loops.append(list(p.exterior.coords)[:-1])
        loops += [list(r.coords)[:-1] for r in p.interiors]
    return m3d.CrossSection(loops)


def prism_front(poly, lo=-50.0, hi=150.0):
    """2D (x,z) outline extruded along +Y from y=lo to y=hi."""
    s = m3d.Manifold.extrude(to_cs(poly), hi - lo).translate((0, 0, -hi))
    # (u,v,w) -> (x=u, y=-w, z=v)
    return s.transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])


def prism_side(poly, lo=-50.0, hi=600.0):
    """2D (y,z) profile extruded along +X from x=lo to x=hi."""
    s = m3d.Manifold.extrude(to_cs(poly), hi - lo).translate((0, 0, lo))
    # (u,v,w) -> (x=w, y=u, z=v)
    return s.transform([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]])


# ---------- front view outline (x,z) ----------
ell = [(LEFT_OPEN_W + LEFT_OPEN_W * math.cos(a), LEFT_OPEN_H + LEFT_OPEN_H * math.sin(a))
       for a in np.linspace(math.pi, 1.5 * math.pi, 64)]           # (0,70) -> (90,0)
front_pts = ell + [(BOT_W, 0.0), (TOP_W, H), (0.0, H)]
front_r = [0] * len(ell) + [2, 30, 6]
front = fillet_polygon(front_pts, front_r)

slope_k = (BOT_W - TOP_W) / H                     # dx per dz of the right wall
xr = lambda z: BOT_W - slope_k * z - T * math.hypot(1, slope_k) - 0.01
front_in = unary_union([
    front.buffer(-T, join_style=2),
    box(-50, LEFT_OPEN_H, 50, 300),                                # left end open above 70
    Polygon([(LEFT_OPEN_W, -50), (LEFT_OPEN_W, T + 0.5), (xr(T + 0.5), T + 0.5), (xr(-50), -50)]),  # open bottom
])

# ---------- side profile (y,z) ----------
side_pts = [(0, 0), (0, FRONT_H), (SLOPE_D, H), (DEPTH, H), (DEPTH, 0)]
side = fillet_polygon(side_pts, [0, 18, 6, 3, 0])
side_in = unary_union([
    side.buffer(-T, join_style=2),
    box(DEPTH - T, -50, 200, H - LIP),                             # open back below the lip
    box(T, -50, 200, T + 0.5),                                     # open bottom
])

body = prism_front(front) ^ prism_side(side)
cavity = prism_front(front_in) ^ prism_side(side_in)
shell = body - cavity

if FRAME:
    W = FRAME_W
    # front face window: inset from the outline, stops W below the front bend
    bend_lo = FRONT_H - 18 / math.tan((math.pi - math.atan2(RISE, SLOPE_D)) / 2)
    fw = front.buffer(-W, join_style=2).intersection(box(-50, W, 600, bend_lo - W))
    win = prism_front(fw, -5, 10)
    # slope window: band around the sloped face, kept W clear of both bends
    p0 = np.array([0, FRONT_H]); p1 = np.array([SLOPE_D, H])
    L = np.linalg.norm(p1 - p0); u = (p1 - p0) / L; nrm = np.array([-u[1], u[0]])
    a, b = 7 + W, L - 3 - W
    band = Polygon([p0 + u * a - nrm * 5, p0 + u * b - nrm * 5, p0 + u * b + nrm * 5, p0 + u * a + nrm * 5])
    win = win + prism_side(band, W, TOP_W - 30 - W)
    # right wall window: profile inset by W, only in a strip around the slanted wall
    strip = Polygon([(xr(-5) - 8, -5), (xr(-5) + 12, -5), (xr(H - 35) + 12, H - 35), (xr(H - 35) - 8, H - 35)])
    win = win + (prism_side(side.buffer(-W, join_style=2)) ^ prism_front(strip))
    shell = shell - win

# Slope the top along the length: lift everything above the front face by
# d(x) = (H_LEFT - H) * (1 - x / TOP_W), blending in over BLEND mm above FRONT_H
# so the 90 mm front face, the lip length and the right end stay unchanged.
def lift(v):
    x, z = v[0], v[2]
    d = (H_LEFT - H) * max(0.0, 1.0 - x / TOP_W)
    s = min(max((z - FRONT_H) / BLEND, 0.0), 1.0)
    return (v[0], v[1], z + d * s)
shell = shell.refine_to_length(8.0).warp(lift)

mesh = shell.to_mesh()
tm = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))
tm.export("cover_frame.stl" if FRAME else "cover.stl")
print("watertight:", tm.is_watertight, "volume cm3: %.1f" % (tm.volume / 1000),
      "bbox:", np.round(tm.bounds, 2).tolist())
