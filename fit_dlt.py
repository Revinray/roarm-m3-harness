"""Fit a 3x4 projective camera (DLT) from tip xyz -> hand-labelled tape pixels; locate box via table plane."""
import json, numpy as np, roarm as R
rows = json.load(open("logs/dlt_points.json"))
manual = [(419,293),(349,285),(501,443),(224,64),(552,445),(499,547),(392,392),(541,165),(392,341),(461,152),(256,408),(584,288)]
X = np.array([r["xyz"] for r in rows], float); U = np.array(manual, float)
A = []
for (x,y,z),(u,v) in zip(X,U):
    A.append([x,y,z,1,0,0,0,0,-u*x,-u*y,-u*z,-u]); A.append([0,0,0,0,x,y,z,1,-v*x,-v*y,-v*z,-v])
P = np.linalg.svd(np.array(A))[2][-1].reshape(3,4)
def proj(p): h = P @ np.r_[p,1]; return h[:2]/h[2]
err = [np.linalg.norm(proj(p)-u) for p,u in zip(X,U)]
print("reprojection err px:", np.round(err,1), " rms", round(float(np.sqrt(np.mean(np.square(err)))),1))
# camera centre
C = -np.linalg.inv(P[:,:3]) @ P[:,3]; print("camera centre (arm frame, mm):", np.round(C))
def ray_table(u, v):
    """intersect pixel ray with taught table plane"""
    d = np.linalg.inv(P[:,:3]) @ np.array([u,v,1.0])
    (cx,cy,cz),(nx,ny,nz) = R.TABLE; n = np.array([nx,ny,nz]); c = np.array([cx,cy,cz])
    t = (n @ (c - C)) / (n @ d); return C + t*d
for name,(u,v) in {"box bottom-front centre":(528,712),"box bottom-front left end":(467,712),"box bottom-front right end":(590,712),
                   "medallion centre":(672,571),"pen stand base":(618,560)}.items():
    p = ray_table(u,v); print(f"{name:28s} px({u},{v}) -> table point ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})")
json.dump({"P": P.tolist(), "C": C.tolist(), "rms_px": float(np.sqrt(np.mean(np.square(err)))), "points": [[list(p), list(u)] for p,u in zip(X.tolist(),U.tolist())]},
          open("logs/cam_dlt.json","w"), indent=1)
