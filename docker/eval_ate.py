#!/usr/bin/env python3
"""ATE RMSE of a TUM body (IMU) trajectory against NTU VIRAL Leica ground truth.

The Leica tracks a prism, so the estimated body pose is converted to the prism position
(p_prism = p_body + R_body * t_body_prism, official lever arm), interpolated at the
ground-truth timestamps (0.1 s association threshold as in the official evaluator) and
rigidly aligned (Umeyama, rotation+translation, no scale). The RMSE without the lever arm
(plain evo-style position APE) is printed too.
Usage: eval_ate.py est_tum.txt ground_truth.csv
"""
import sys
import numpy as np

T_BODY_PRISM = np.array([-0.293656, -0.012288, -0.273095])


def quat_to_R(q):
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def umeyama(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    S = np.eye(3)
    if np.linalg.det(Vt.T @ U.T) < 0:
        S[2, 2] = -1
    R = Vt.T @ S @ U.T
    return R, md - R @ ms


def ate(est_p, gt_p):
    R, t = umeyama(est_p, gt_p)
    e = np.linalg.norm((est_p @ R.T + t) - gt_p, axis=1)
    return np.sqrt((e ** 2).mean()), e.max()


def main():
    est = np.loadtxt(sys.argv[1], ndmin=2)
    gt = np.loadtxt(sys.argv[2], delimiter=',', skiprows=1)
    gt_t, gt_p = gt[:, 2] * 1e-9, gt[:, 3:6]
    est = est[np.argsort(est[:, 0])]
    et, ep, eq = est[:, 0], est[:, 1:4], est[:, 4:8]
    prism = ep + np.einsum('nij,j->ni', quat_to_R(eq), T_BODY_PRISM)
    idx = np.searchsorted(et, gt_t)
    ok = (idx > 0) & (idx < len(et))
    i1 = np.clip(idx, 1, len(et) - 1)
    i0 = i1 - 1
    dt0, dt1 = gt_t - et[i0], et[i1] - gt_t
    ok &= (np.minimum(dt0, dt1) <= 0.1)
    w = np.clip(dt0 / np.maximum(et[i1] - et[i0], 1e-9), 0, 1)[:, None]
    p_pr = (1 - w) * prism[i0] + w * prism[i1]
    p_bd = (1 - w) * ep[i0] + w * ep[i1]
    n = int(ok.sum())
    cov = n / len(gt_t)
    rmse, emax = ate(p_pr[ok], gt_p[ok])
    rmse_nl, _ = ate(p_bd[ok], gt_p[ok])
    length = np.linalg.norm(np.diff(gt_p[ok], axis=0), axis=1).sum()
    print(f'[ate] est_poses={len(et)} matched_gt={n}/{len(gt_t)} ({100*cov:.1f}%) gt_length={length:.1f}m')
    print(f'[ate] ATE_RMSE={rmse:.4f} m (prism lever arm)  max={emax:.4f} m  ATE_RMSE_no_lever={rmse_nl:.4f} m')
    print(f'ATE_RMSE {rmse:.4f}\nATE_RMSE_NOLEVER {rmse_nl:.4f}\nCOVERAGE {cov:.4f}')


if __name__ == '__main__':
    main()
