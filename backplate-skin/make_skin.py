#!/usr/bin/env python3
"""
Carbon-fibre-look 3D printed skin for the bench / drawer backplate.

Generates print-ready STL pieces (split to fit your printer bed), each as two
bodies so a 2-colour printer (AMS / MMU / toolchanger) can print a 2x2 twill
carbon weave into the visible face:

    <piece>_base.stl   -> colour A (e.g. matte black)
    <piece>_weave.stl  -> colour B (e.g. dark grey / silk black / charcoal)

Load both files of a piece together and answer "yes" when the slicer asks to
load them as a single object with multiple parts.

Every dimension is in millimetres and sits in the PARAMETERS block below, or can
be overridden on the command line, e.g.:

    python3 make_skin.py --bed 256 256 --thickness 2.0 --cell 4
    python3 make_skin.py --bed 256 256            # smaller printer, more pieces
    python3 make_skin.py --lip 6                  # add a return lip into the openings

Coordinates (front view): x = left -> right, y = floor -> top, origin at the
bottom-left corner of the full-height part of the panel. The STLs are already
flipped face-down for printing (smoothest possible visible face).
"""
import argparse
import math
import os

import numpy as np
import manifold3d as m3d
import trimesh
from shapely.geometry import Polygon, box, MultiPolygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

# --------------------------------------------------------------------------
# PARAMETERS (from the hand-drawn dimension sketch)
# --------------------------------------------------------------------------
W_TOP = 1365.0          # overall width at the top
H = 280.0               # overall height
NOTCH_H = 15.0          # height of the step at the bottom-left
NOTCH_W = 30.0          # width of the step at the bottom-left

OPEN_Y0 = 30.0          # bottom rail
OPEN_Y1 = H - 30.0      # top rail -> openings are 220 tall
# (left x, width) of each drawer opening:  70 | 385 | 50 | 347 | 155 | 347 | 10
OPENINGS = [(70.0, 385.0), (505.0, 347.0), (1007.0, 347.0)]

LAYER = 0.2


def parse():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--bed", nargs=2, type=float, default=[350, 350],
                   metavar=("X", "Y"), help="printer bed size (default 350 350, Creality K2 Plus)")
    p.add_argument("--margin", type=float, default=3,
                   help="keep pieces this far inside the bed edge (default 3)")
    p.add_argument("--thickness", type=float, default=2.0, help="skin thickness (default 2.0)")
    p.add_argument("--cell", type=float, default=4.0,
                   help="twill tow width; each visible float is 2 cells long (default 4)")
    p.add_argument("--weave-depth", type=float, default=0.4,
                   help="depth of the 2-colour weave layer (default 0.4 = 2 layers)")
    p.add_argument("--chamfer", type=float, default=0.6, help="outer & opening edge chamfer")
    p.add_argument("--seam-chamfer", type=float, default=0.4,
                   help="chamfer at joints between pieces (makes seams read as panel lines)")
    p.add_argument("--seam-gap", type=float, default=0.1,
                   help="clearance removed from each side of a joint")
    p.add_argument("--lip", type=float, default=0.0,
                   help="depth of a return lip into each opening (0 = none)")
    p.add_argument("--lip-wall", type=float, default=1.2, help="lip wall thickness")
    p.add_argument("--lip-clearance", type=float, default=0.3,
                   help="gap between lip and the wooden opening edge")
    p.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl"))
    return p.parse_args()


# --------------------------------------------------------------------------
# geometry helpers
# --------------------------------------------------------------------------
def outline():
    return Polygon([(0, NOTCH_H), (NOTCH_W, NOTCH_H), (NOTCH_W, 0),
                    (W_TOP, 0), (W_TOP, H), (0, H)])


def opening_polys():
    return [box(x, OPEN_Y0, x + w, OPEN_Y1) for x, w in OPENINGS]


def polys_of(g):
    if g.is_empty:
        return []
    if isinstance(g, Polygon):
        return [g]
    if isinstance(g, MultiPolygon):
        return list(g.geoms)
    return [p for p in getattr(g, "geoms", []) if isinstance(p, Polygon)]


def xsec(g):
    contours = []
    for p in polys_of(g):
        p = orient(p, 1.0)
        contours.append(np.asarray(p.exterior.coords)[:-1])
        for r in p.interiors:
            contours.append(np.asarray(r.coords)[:-1])
    return m3d.CrossSection(contours) if contours else m3d.CrossSection()


def slab(g, z0, z1):
    if g.is_empty or z1 <= z0:
        return m3d.Manifold()
    return m3d.Manifold.extrude(xsec(g), z1 - z0).translate((0, 0, z0))


def inset(g, d):
    return g if d <= 0 else g.buffer(-d, join_style="mitre")


def twill(bounds, cell):
    """Colour-B cells of a 2/2 twill, in global coords so it runs across joints."""
    x0, y0, x1, y1 = bounds
    i0, i1 = int(math.floor(x0 / cell)) - 2, int(math.ceil(x1 / cell)) + 2
    j0, j1 = int(math.floor(y0 / cell)) - 1, int(math.ceil(y1 / cell)) + 1
    boxes = []
    for j in range(j0, j1):
        # in each row the pattern is BBAA repeating, shifted by one cell per row
        start = i0 + ((-(i0 + j)) % 4)
        for i in range(start, i1, 4):
            boxes.append(box(i * cell, j * cell, (i + 2) * cell, (j + 1) * cell))
    return unary_union(boxes)


# --------------------------------------------------------------------------
# splitting
# --------------------------------------------------------------------------
def choose_cuts(length, reach, preferred, snap=40.0):
    """Fewest pieces that fit, evenly spaced; a cut snaps to a preferred position
    (stile centre) when one is within `snap` mm and the pieces still fit."""
    n = max(1, math.ceil(length / reach))
    cuts = []
    for k in range(1, n):
        ideal = length * k / n
        near = [c for c in preferred if abs(c - ideal) <= snap]
        cuts.append(min(near, key=lambda c: abs(c - ideal)) if near else ideal)
    spans = np.diff([0.0] + cuts + [length])
    if spans.max() > reach:   # snapping broke the fit: fall back to even cuts
        cuts = [length * k / n for k in range(1, n)]
    return cuts


def layout(bed_x, bed_y, margin):
    rx, ry = bed_x - 2 * margin, bed_y - 2 * margin
    # orient so the long bed axis runs along the panel
    if ry > rx:
        rx, ry = ry, rx
    edges = [0.0] + [x for x, w in OPENINGS for x in (x, x + w)] + [W_TOP]
    stile_centres = [(edges[k] + edges[k + 1]) / 2 for k in range(0, len(edges), 2)]
    xcuts = choose_cuts(W_TOP, rx, stile_centres)
    n_rows = max(1, math.ceil(H / ry))
    # horizontal joints go through the opening band, evenly spaced
    ycuts = [OPEN_Y0 + (OPEN_Y1 - OPEN_Y0) * k / n_rows for k in range(1, n_rows)]
    if n_rows > 1 and max(np.diff([0] + ycuts + [H])) > ry:
        raise SystemExit("bed too small for this panel height")
    return xcuts, ycuts


# --------------------------------------------------------------------------
def main():
    a = parse()
    os.makedirs(a.out, exist_ok=True)
    for f in os.listdir(a.out):
        if f.endswith(".stl"):
            os.remove(os.path.join(a.out, f))

    t = a.thickness
    skin_full = outline()
    holes = opening_polys()
    hole_shrink = (a.lip_clearance + a.lip_wall) if a.lip > 0 else 0.0
    skin = skin_full.difference(unary_union([h.buffer(-hole_shrink, join_style="mitre")
                                             for h in holes]))
    lip_ring = None
    if a.lip > 0:
        lip_ring = unary_union([h.buffer(-a.lip_clearance, join_style="mitre").difference(
            h.buffer(-a.lip_clearance - a.lip_wall, join_style="mitre")) for h in holes])

    xcuts, ycuts = layout(*a.bed, a.margin)
    xs = [-10.0] + xcuts + [W_TOP + 10.0]
    ys = [-10.0] + ycuts + [H + 10.0]

    n_layers = int(round(t / LAYER))
    weave_layers = int(round(a.weave_depth / LAYER))
    pieces = []
    rows = len(ys) - 1
    for r in range(rows):
        for c in range(len(xs) - 1):
            cell = box(xs[c], ys[r], xs[c + 1], ys[r + 1])
            cell_cl = inset(cell, a.seam_gap)
            region = skin.intersection(cell_cl)
            for k, comp in enumerate(sorted(polys_of(region), key=lambda p: p.bounds[0])):
                if comp.area < 1:
                    continue
                name = f"R{rows - r}C{c + 1}" + (chr(ord('a') + k) if len(polys_of(region)) > 1 else "")
                pieces.append((name, comp, cell_cl))

    report = []
    for name, comp, cell_cl in pieces:
        weave2d = twill(comp.bounds, a.cell)
        body = m3d.Manifold()
        weave = m3d.Manifold()
        # z = 0 is the back (against the wood), z = t is the visible face.
        # The face edges are chamfered with one inset per printed layer.
        for k in range(n_layers):               # k = 0 is the outermost face layer
            z1 = t - k * LAYER
            z0 = z1 - LAYER
            d_out = max(a.chamfer - k * LAYER, 0)
            d_seam = max(a.seam_chamfer - k * LAYER, 0)
            layer = inset(skin, d_out)
            layer = layer.intersection(inset(cell_cl, d_seam)).intersection(comp.buffer(0.01))
            if layer.is_empty:
                continue
            body += slab(layer, z0, z1)
            if k < weave_layers:
                weave += slab(layer.intersection(weave2d), z0, z1)
        if lip_ring is not None:
            lip = lip_ring.intersection(comp)
            body += slab(lip, -a.lip, 0.5 * LAYER)
        base = body - weave

        # flip face-down for printing: rotate 180 deg about Y, drop to bed, centre
        def to_print(mf):
            return mf.rotate((0, 180, 0)).translate((0, 0, t))
        minx, miny, maxx, maxy = comp.bounds
        shift = (-(-(minx + maxx) / 2), -(miny + maxy) / 2, 0)  # x is negated by the flip

        for part, mf in (("base", base), ("weave", weave)):
            if mf.is_empty():
                continue
            mesh = to_print(mf).translate(shift).to_mesh()
            tm = trimesh.Trimesh(vertices=mesh.vert_properties[:, :3], faces=mesh.tri_verts,
                                 process=True)
            tm.export(os.path.join(a.out, f"{name}_{part}.stl"))
        bb = to_print(base).translate(shift).bounding_box()
        report.append((name, comp.bounds, bb[3] - bb[0], bb[4] - bb[1], base.volume() + weave.volume()))

    print(f"x joints at: {[round(x, 1) for x in xcuts]}  y joints at: {[round(y, 1) for y in ycuts]}")
    tot = 0
    for name, b, wx, wy, vol in report:
        tot += vol
        print(f"{name:6s} x {b[0]:7.1f}-{b[2]:7.1f}  y {b[1]:5.1f}-{b[3]:5.1f}   "
              f"print footprint {wx:6.1f} x {wy:6.1f} mm   {vol / 1000 * 1.24:5.0f} g PLA")
    print(f"total ~{tot / 1000 * 1.24:.0f} g PLA, {len(report)} pieces")
    return a, skin, pieces, xcuts, ycuts


if __name__ == "__main__":
    main()
