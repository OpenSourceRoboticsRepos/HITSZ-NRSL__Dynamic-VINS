#!/usr/bin/env python3
"""ATE RMSE (SE(3) Umeyama alignment, no scale, as in the TUM benchmark tool) and
translational RPE over 1 s of a Dynamic-VINS result csv against a TUM ground-truth file.
usage: evaluate_ate.py vins_result_no_loop.csv groundtruth.txt [max_dt=0.02]
csv: t[ns],px,py,pz,qw,qx,qy,qz,vx,vy,vz,"""
import sys
import numpy as np

est_f, gt_f = sys.argv[1], sys.argv[2]
max_dt = float(sys.argv[3]) if len(sys.argv) > 3 else 0.02
est = []
for line in open(est_f):
    p = [x for x in line.strip().split(",") if x]
    if len(p) >= 4:
        est.append([float(p[0]) * 1e-9, float(p[1]), float(p[2]), float(p[3])])
est = np.array(est)
gt = np.array([[float(x) for x in l.split()[:4]] for l in open(gt_f) if l.strip() and l[0] != "#"])
if len(est) < 10:
    print(f"[ate] only {len(est)} poses estimated"); sys.exit(2)
idx = np.searchsorted(gt[:, 0], est[:, 0])
pairs = []
for i, j in enumerate(idx):
    c = [k for k in (j - 1, j) if 0 <= k < len(gt)]
    k = min(c, key=lambda k: abs(gt[k, 0] - est[i, 0]))
    if abs(gt[k, 0] - est[i, 0]) < max_dt:
        pairs.append((i, k))
E = est[[i for i, _ in pairs], 1:4]; G = gt[[k for _, k in pairs], 1:4]
T = est[[i for i, _ in pairs], 0]
mu_e, mu_g = E.mean(0), G.mean(0)
U, S, Vt = np.linalg.svd((G - mu_g).T @ (E - mu_e))
D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt))
R = U @ D @ Vt
A = (R @ E.T).T + (mu_g - R @ mu_e)
err = np.linalg.norm(A - G, axis=1)
ate = float(np.sqrt((err ** 2).mean()))
# translational RPE over delta = 1 s (positions only, aligned frame)
rpe = []
for a in range(len(T)):
    b = np.searchsorted(T, T[a] + 1.0)
    if b < len(T) and abs(T[b] - T[a] - 1.0) < 0.1:
        rpe.append(np.linalg.norm((A[b] - A[a]) - (G[b] - G[a])))
rpe = float(np.sqrt(np.mean(np.square(rpe)))) if rpe else float("nan")
span = T[-1] - T[0]
gspan = gt[-1, 0] - gt[0, 0]
print(f"ATE_RMSE={ate:.4f} m  ATE_max={err.max():.4f} m  T.RPE(1s,trans-only)={rpe:.4f} m/s  "
      f"poses={len(est)} matched={len(pairs)} span={span:.1f}s/{gspan:.1f}s")
