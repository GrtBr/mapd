"""Partially-open cover, generated from hand sketches (front / left / right views).

Axes: X = width (left -> right), Y = depth (front face y=0 -> back y=63), Z = height.

Run:
  python3 cover.py           -> cover.stl  (the cover itself)
  python3 cover.py --frame   -> skeleton test-fit frame, print-ready for a Creality K2 Plus:
        cover_frame.stl            assembled frame (for viewing)
        cover_frame_left.stl       left half,  front face down, print orientation
        cover_frame_right.stl      right half, front face down, print orientation
        cover_frame_joiner.stl     sleeve that joins the halves, standing on end
        cover_frame_plate1_left_k2plus.stl   plate 1: left half + joiner (350 x 350)
        cover_frame_plate2_right_k2plus.stl  plate 2: right half
  python3 cover.py --tseam   -> U-channel T-seam for a 10 mm butt-joint gap:
        cover_tseam.stl            in place (for viewing)
        cover_tseam_print.stl      standing on end, print orientation
"""
import math
import sys
import numpy as np
import manifold3d as m3d
import trimesh
from shapely.geometry import Polygon, box
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

FRAME = "--frame" in sys.argv

# ---------------- parameters (mm) ----------------
T = 2.0              # wall thickness
LIFT = 50.0          # extra height added after the first test fit (opens the left gap by 50)
H = 130.0 + LIFT     # height at the right end of the top (x = TOP_W)
H_LEFT = 145.0 + LIFT  # height at the left end; top slopes down to H at x = TOP_W
SLOPE_DEG = 40.0     # sloped front-top angle from horizontal as installed = overhang angle
                     # from vertical when printed front-face-down (<= 45 needs no support)
SLOPE_D = 45.0       # horizontal depth of the slope
TOP_D = 18.0         # flat top depth
DEPTH = SLOPE_D + TOP_D  # 63
LIP = 20.0           # rear lip hanging down from the top
RISE = SLOPE_D * math.tan(math.radians(SLOPE_DEG))  # 37.8 mm
FRONT_H = H - RISE   # vertical front face height at the right end (142.2); grows to 157.2 at the left
TOP_W = 480.0        # top length (left edge -> start of right slope)
BOT_W = 570.0        # overall length at the bottom (90 + 480)
LEFT_OPEN_H = 70.0   # left end: closed (curved corner wall) up to this height, open above
LEFT_OPEN_W = 90.0   # curved bottom-left corner runs this far along the bottom
END_CAP_DROP = 13.0  # left end closed from this far below the front-face top, up to the top
STEP_H = 5.0         # step cut along the bottom of the right wall (behind the bottom lip)
GUSSET = 13.0        # lip shoulder-support (gusset) leg length, 45 deg
CURVE_D = 30.0       # curved bottom-left corner wall only reaches this far back from the front
BOT_LIP = 20.0       # inward lip along the bottom edge of the front face
BEND_R = 6.0 if FRAME else 18.0  # front-face -> slope bend (small on the frame: it sits on the bed)
SEG = 48             # arc resolution

# frame / printing
FRAME_W = 10.0       # rim width around windows
RIB = 8.0            # rib between slope windows (keeps every bridge < 40 mm)
MAX_WIN = 38.0       # widest slope window = longest bridge
SPLIT_X = 285.0      # halves split here (each ~285 mm, fits the 350 mm K2 Plus bed)

# T-strip seam (python3 cover.py --tseam): covers a straight butt joint with a 10 mm gap
SEAM_X = SPLIT_X     # centre of the joint
SEAM_W = 30.0        # cap width (10 mm overlap onto each half)
SEAM_STEM = 10.0     # stem width = gap between the halves
SEAM_FIT = 0.2       # clearance each side of the wall in the U-channel slot
SEAM_LEAD = 0.5      # slot mouth opened this much over the last 1 mm (lead-in)
JOINT = 20.0         # solid rib across the split; the joiner sleeve sits here
FIN = 1.2            # snap-off fin thickness under the lip
FIN_GAP = 0.3        # air gap between fin and lip (like a support z-gap)
FIT = 0.2            # joiner clearance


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
    polys = [poly] if poly.geom_type == "Polygon" else list(poly.geoms)
    polys = [p for p in polys if p.geom_type == "Polygon" and p.area > 1e-6]   # drop stray lines/points
    loops = []
    for p in polys:
        p = orient(p, 1.0)
        loops.append(list(p.exterior.coords)[:-1])
        loops += [list(r.coords)[:-1] for r in p.interiors]
    return m3d.CrossSection(loops)


def prism_front(poly, lo=-50.0, hi=150.0):
    """2D (x,z) outline extruded along Y from y=lo to y=hi."""
    s = m3d.Manifold.extrude(to_cs(poly), hi - lo).translate((0, 0, -hi))
    return s.transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])   # (u,v,w)->(u,-w,v)


def prism_side(poly, lo=-50.0, hi=600.0):
    """2D (y,z) profile extruded along X from x=lo to x=hi."""
    s = m3d.Manifold.extrude(to_cs(poly), hi - lo).translate((0, 0, lo))
    return s.transform([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]])    # (u,v,w)->(w,u,v)


def lift(v):
    """Slope the top along the length: lift everything above the front face by
    d(x) = (H_LEFT - H)(1 - x/TOP_W), stretching only the flat front face (z 72..82),
    so the slope angle, top, lip and right end are unchanged."""
    x, z = v[0], v[2]
    d = (H_LEFT - H) * max(0.0, 1.0 - x / TOP_W)
    s = min(max((z - 72.0) / 10.0, 0.0), 1.0)
    return (v[0], v[1], z + d * s)


def finish(man):
    return man.refine_to_length(8.0).warp(lift)


def export(man, name):
    mesh = man.to_mesh()
    tm = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))
    tm.export(name)
    print(f"{name:32s} watertight={tm.is_watertight}  vol={tm.volume/1000:6.1f} cm3  "
          f"size={np.round(tm.extents, 1).tolist()}")
    return tm


# ---------- front view outline (x,z) ----------
ell = [(LEFT_OPEN_W + LEFT_OPEN_W * math.cos(a), LEFT_OPEN_H + LEFT_OPEN_H * math.sin(a))
       for a in np.linspace(math.pi, 1.5 * math.pi, 64)]           # (0,70) -> (90,0)
front = fillet_polygon(ell + [(BOT_W, 0.0), (TOP_W, H), (0.0, H)], [0] * len(ell) + [2, 30, 6])

slope_k = (BOT_W - TOP_W) / H                     # dx per dz of the right wall
xr = lambda z: BOT_W - slope_k * z - T * math.hypot(1, slope_k) - 0.01
front_in = unary_union([
    front.buffer(-T, join_style=2),
    box(-50, LEFT_OPEN_H, 50, FRONT_H - END_CAP_DROP),             # left end open from 70 up to the end cap
    Polygon([(LEFT_OPEN_W, -50), (LEFT_OPEN_W, T + 0.5), (xr(T + 0.5), T + 0.5), (xr(-50), -50)]),
])

# ---------- side profile (y,z) ----------
side = fillet_polygon([(0, 0), (0, FRONT_H), (SLOPE_D, H), (DEPTH, H), (DEPTH, 0)],
                      [0, BEND_R, 6, 3, 0])
side_in = unary_union([
    side.buffer(-T, join_style=2),
    box(DEPTH - T, -50, 200, H - LIP),                             # open back below the lip
    box(BOT_LIP, -50, 200, T + 0.5),                               # open bottom behind the bottom lip
])

shell = (prism_front(front) ^ prism_side(side)) - (prism_front(front_in) ^ prism_side(side_in))
# curved bottom-left corner wall: keep only the front CURVE_D mm of it
shell = shell - m3d.Manifold.cube((LEFT_OPEN_W + 1, 200, LEFT_OPEN_H + 1)).translate((-1, CURVE_D, -1))

# x-intervals of the slope windows (frame): left of the joint and right of it, ribs between.
# Also used to place the lip gussets (at window centres, clear of the frame's snap-off fins).
def spans(a, b):
    n = math.ceil((b - a + RIB) / (MAX_WIN + RIB))
    w = (b - a - (n - 1) * RIB) / n
    return [(a + i * (w + RIB), a + i * (w + RIB) + w) for i in range(n)]

win_x = spans(FRAME_W, SPLIT_X - JOINT / 2) + spans(SPLIT_X + JOINT / 2, TOP_W - 30 - FRAME_W)

# right wall: 5 mm step cut along its bottom edge, behind the bottom lip (inner corner rounded)
step2d = fillet_polygon([(BOT_LIP, -5), (200, -5), (200, STEP_H), (BOT_LIP, STEP_H)], [0, 0, 0, 3])
shell = shell - prism_side(step2d, TOP_W, BOT_W + 50)

# shoulder supports: 45 deg gussets in the corner between the flat top and the rear lip
g = GUSSET
gus2d = Polygon([(DEPTH - T + 0.5, H - T + 0.5), (DEPTH - T - g, H - T + 0.5), (DEPTH - T + 0.5, H - T - g)])
shell = shell + m3d.Manifold.batch_boolean(
    [prism_side(gus2d, (a + b) / 2 - T / 2, (a + b) / 2 + T / 2) for a, b in win_x], m3d.OpType.Add)

if "--tseam" in sys.argv:
    # U-channel T-seam for a straight butt joint with a SEAM_STEM gap at SEAM_X.
    # Each cover half's edge slides into a slot between an outer and an inner cap:
    #   outer cap  SEAM_W wide, T thick, outside of front face, slope and top
    #   inner cap  SEAM_W wide, T thick, inside of front face, slope and top
    #   slot       wall T + SEAM_FIT clearance each side; mouths opened SEAM_LEAD for 1 mm (lead-in)
    #   stem       SEAM_STEM wide, fills the gap between the halves (also across both lips)
    # Neither cap goes under the bottom lip or behind/inside the rear lip, so mounting faces stay clear.
    C = SEAM_FIT
    x0, x1 = SEAM_X - SEAM_W / 2, SEAM_X + SEAM_W / 2
    xs, xe = SEAM_X - SEAM_STEM / 2, SEAM_X + SEAM_STEM / 2
    clip_out = box(-T - 5, 0, DEPTH, H + T + 5)
    clip_in = box(-T - 5, 2 * T + C + 0.01, DEPTH - 2 * T - C - 0.01, H + T + 5)
    band = lambda a, b: side.buffer(a, join_style=1).difference(side.buffer(b, join_style=1))
    def caps(lead):
        return (band(C + T, C + lead).intersection(clip_out)
                .union(band(-T - C - lead, -2 * T - C).intersection(clip_in)))
    seam = (prism_side(caps(SEAM_LEAD), x0, x0 + 1) + prism_side(caps(0), x0 + 1, x1 - 1)
            + prism_side(caps(SEAM_LEAD), x1 - 1, x1))
    # stem across the walls + clearance (bridges between the two caps when printed on end)
    stem_clip = (box(-T - 5, 0, DEPTH, H + T + 5)
                 .difference(box(T + C + 0.01, -5, 200, T + C + 0.01))             # not the open bottom
                 .difference(box(DEPTH - T - C - 0.01, -5, 200, H - T - C - 0.01)))  # not the open back
    seam = seam + prism_side(band(C + 0.05, -T - C - 0.05).intersection(stem_clip), xs, xe)  # overlaps caps slightly
    # stem across the lips: they hang free of the caps, so they taper at 45 deg (0.5 mm steps)
    # from the wall they hang from -> no support needed
    for j in range(int(SEAM_STEM / 0.5)):
        lo = xs + 0.5 * j
        bl = box(0.5 * j, 0, 0.5 * (j + 1), T)                                    # bottom lip, from the front
        rl = box(DEPTH - T, H - T - 0.5 * (j + 1), DEPTH, H - T - 0.5 * j)        # rear lip, from the top
        seam = seam + prism_side(bl.union(rl), lo, xe)
    seam = finish(seam)
    export(seam, "cover_tseam.stl")
    ON_END = [[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]]       # (x,y,z) -> (y, z, x): standing on its end
    p = seam.transform(ON_END); b = p.bounding_box()
    export(p.translate((-b[0], -b[1], -b[2])), "cover_tseam_print.stl")
    sys.exit()

if not FRAME:
    export(finish(shell), "cover.stl")
    sys.exit()

# ================= skeleton frame =================
W = FRAME_W
p0 = np.array([0.0, FRONT_H]); p1 = np.array([SLOPE_D, H])
L = np.linalg.norm(p1 - p0); u = (p1 - p0) / L
n_out = np.array([-u[1], u[0]]); n_in = -n_out
bend_t = BEND_R / math.tan(math.radians(90 + SLOPE_DEG) / 2)      # tangent length of front bend
top_t = 6 / math.tan(math.radians(180 - SLOPE_DEG) / 2)

rib_x = [(win_x[i][1] + win_x[i + 1][0]) / 2 for i in range(len(win_x) - 1)
         if abs((win_x[i][1] + win_x[i + 1][0]) / 2 - SPLIT_X) > 1]

# 1) front face window (lies on the bed when printing, so any span is fine), split at the joint
fw = front.buffer(-W, join_style=2).intersection(box(-50, W, 600, FRONT_H - bend_t - W))
fw = fw.difference(box(SPLIT_X - JOINT / 2, -50, SPLIT_X + JOINT / 2, 300))
win = prism_front(fw, -5, 10)

# 2) slope windows: band on the sloped face, W clear of both bends, ribbed so bridges < MAX_WIN
a, b = bend_t + W, L - top_t - W
band = Polygon([p0 + u * a - n_out * 5, p0 + u * b - n_out * 5,
                p0 + u * b + n_out * 5, p0 + u * a + n_out * 5])
for x0, x1 in win_x:
    win = win + prism_side(band, x0, x1)

# 3) right wall window: pointed (45 deg) towards the back, so it needs no bridge when printed
#    front-down. In-plane distance along the slanted wall = z * sec(wall angle).
sec = math.hypot(1, slope_k)
y_lo, y_hi = W, DEPTH - W
dz = (y_hi - y_lo) / sec
gable = unary_union([Polygon([(y_lo, zc - dz), (y_hi, zc), (y_lo, zc + dz)])
                     for zc in np.arange(W + dz, H - 35, 2 * dz + RIB)])   # stacked pointed windows
strip = Polygon([(xr(-5) - 8, -5), (xr(-5) + 12, -5), (xr(H - 35) + 12, H - 35), (xr(H - 35) - 8, H - 35)])
win = win + (prism_side(side.buffer(-W, join_style=2).intersection(gable)) ^ prism_front(strip))

frame = shell - win

# 4) snap-off fins under the lip, standing on the slope ribs (lip is a ceiling when front-down)
inner_slope = Polygon([p0 + n_in * (T - 0.6) - u * 50, p1 + n_in * (T - 0.6) + u * 50,
                       p1 + n_in * 200 + u * 50, p0 + n_in * 200 - u * 50])
fin2d = box(0, H - LIP + 1, DEPTH - T - FIN_GAP, H - 5).intersection(inner_slope)
fins = [prism_side(fin2d, xc - FIN / 2, xc + FIN / 2) for xc in rib_x]
frame = frame + m3d.Manifold.batch_boolean(fins, m3d.OpType.Add)

# 5) joiner sleeve: fits inside front face / slope / top at the joint rib
sleeve2d = side.buffer(-T - FIT, join_style=1).difference(side.buffer(-2 * T - FIT, join_style=1))
sleeve2d = sleeve2d.intersection(box(-1, 15, DEPTH - 8, H + 1))
joiner = prism_side(sleeve2d, SPLIT_X - JOINT / 2 + 0.5, SPLIT_X + JOINT / 2 - 0.5)

frame = finish(frame)
joiner = finish(joiner)
export(frame, "cover_frame.stl")

# ---------- print layout (K2 Plus, 350 x 350) ----------
FRONT_DOWN = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]  # (x,y,z) -> (x, -z, y): front face on bed
ON_END = [[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]]       # (x,y,z) -> (y, z, x): joiner standing
def to_bed(man, at=(0, 0)):
    b = man.bounding_box()
    return man.translate((at[0] - b[0], at[1] - b[1], -b[2]))

left = to_bed(frame.trim_by_plane((-1, 0, 0), -SPLIT_X).transform(FRONT_DOWN))
right = to_bed(frame.trim_by_plane((1, 0, 0), SPLIT_X).transform(FRONT_DOWN))
jn = to_bed(joiner.transform(ON_END))
export(left, "cover_frame_left.stl")
export(right, "cover_frame_right.stl")
export(jn, "cover_frame_joiner.stl")

# two plates (each half is ~285 x 195 on the bed); joiner lies beside the left half, turned 90 deg
jn_flat = jn.rotate((0, 0, 90))
lb = left.bounding_box()
plates = {"cover_frame_plate1_left_k2plus.stl": to_bed(left, (10, 10)) + to_bed(jn_flat, (10, 10 + (lb[4] - lb[1]) + 10)),
          "cover_frame_plate2_right_k2plus.stl": to_bed(right, (10, 10))}
for name, p in plates.items():
    pt = export(p, name)
    assert (pt.bounds[1] <= 350).all(), f"{name} does not fit the K2 Plus"
