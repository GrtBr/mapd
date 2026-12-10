import trimesh, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
import sys
SRC = sys.argv[1] if len(sys.argv) > 1 else "cover.stl"
m = trimesh.load(SRC); V = m.vertices - m.bounds.mean(0); F = m.faces
def render(az, el, W=700, Hh=450):
    a, e = np.radians(az), np.radians(el)
    fwd = np.array([np.cos(e)*np.sin(a), -np.cos(e)*np.cos(a), np.sin(e)])  # camera->origin dir reversed
    right = np.cross([0,0,1], fwd); right /= np.linalg.norm(right); up = np.cross(fwd, right)
    P = np.c_[V@right, V@up, V@fwd]; s = 0.85*min(W, Hh)/ (np.ptp(P[:, :2], 0).max())
    X = P[:,0]*s + W/2; Y = Hh/2 - P[:,1]*s; Z = P[:,2]
    n = m.face_normals; L = (fwd*0.6 + up*0.5 + right*0.3); L/=np.linalg.norm(L)
    sh = 0.25 + 0.75*np.abs(n@L)
    img = np.ones((Hh, W, 3)); zb = np.full((Hh, W), -np.inf)
    for f, c in zip(F, sh):
        x, y, z = X[f], Y[f], Z[f]
        x0, x1 = int(max(x.min(),0)), int(min(x.max()+1, W)); y0, y1 = int(max(y.min(),0)), int(min(y.max()+1, Hh))
        if x0>=x1 or y0>=y1: continue
        gx, gy = np.meshgrid(np.arange(x0,x1)+.5, np.arange(y0,y1)+.5)
        d = (y[1]-y[2])*(x[0]-x[2]) + (x[2]-x[1])*(y[0]-y[2])
        if abs(d) < 1e-9: continue
        w0 = ((y[1]-y[2])*(gx-x[2]) + (x[2]-x[1])*(gy-y[2]))/d
        w1 = ((y[2]-y[0])*(gx-x[2]) + (x[0]-x[2])*(gy-y[2]))/d; w2 = 1-w0-w1
        ins = (w0>=-1e-6)&(w1>=-1e-6)&(w2>=-1e-6); zz = w0*z[0]+w1*z[1]+w2*z[2]
        sub = zb[y0:y1, x0:x1]; upd = ins & (zz > sub)
        sub[upd] = zz[upd]; img[y0:y1, x0:x1][upd] = np.array([0.25,0.45,0.95])*c
    return img
views = [(-35, 25, "3/4 view (front, from right)"), (35, 25, "3/4 view (front, from left)"), (200, 30, "Back (open) - shows inside"),
         (-70, 15, "Left end (open above 70 mm)"), (0, 0, "Front view"), (90, 0, "Right side view")]
fig, axs = plt.subplots(2, 3, figsize=(18, 8))
for ax, (az, el, t) in zip(axs.flat, views):
    ax.imshow(render(az, el)); ax.set_title(t); ax.axis("off")
plt.tight_layout(); plt.savefig(SRC.replace(".stl", "_preview.png"), dpi=100)
