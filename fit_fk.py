"""Fit planar forward kinematics to firmware-reported tip positions.
r = sqrt(x^2+y^2); model: r = L1 sin(s) + L2 sin(s+e+o2) + L3 sin(s+e+t+o3) + r0
                           z = L1 cos(s) + L2 cos(s+e+o2) + L3 cos(s+e+t+o3) + z0"""
import json, numpy as np
S = json.load(open("logs/fk_samples.json"))
J = np.array([[d["s"], d["e"], d["t"]] for d in S]); X = np.array([[np.hypot(d["x"], d["y"]), d["z"]] for d in S])
def fk(p, J):
    L1, L2, L3, o2, o3, r0, z0 = p; s, e, t = J.T
    a2, a3 = s + e + o2, s + e + t + o3
    return np.c_[L1*np.sin(s) + L2*np.sin(a2) + L3*np.sin(a3) + r0, L1*np.cos(s) + L2*np.cos(a2) + L3*np.cos(a3) + z0]
p = np.array([240, 220, 130, 0, 0, 0, 0], float)
for it in range(60):
    r = (fk(p, J) - X).ravel(); Jm = np.zeros((r.size, p.size))
    for i in range(p.size):
        dp = np.zeros_like(p); dp[i] = 1e-5; Jm[:, i] = ((fk(p+dp, J) - X).ravel() - r) / 1e-5
    p -= np.linalg.lstsq(Jm, r, rcond=None)[0]
res = fk(p, J) - X
print("params L1,L2,L3,o2,o3,r0,z0 =", np.round(p, 3).tolist())
print("residual rms %.3f mm, max %.3f mm" % (np.sqrt((res**2).mean()), abs(res).max()))
json.dump({"model": "planar3", "params": p.tolist(), "rms_mm": float(np.sqrt((res**2).mean()))}, open("logs/fk_fit.json", "w"), indent=1)
