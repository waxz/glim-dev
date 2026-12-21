#!/usr/bin/env python3
"""Trajectory accuracy against ground truth: ATE after a rigid alignment, and RPE (docs/lio_design.md, L1 / L3).

    python lio/tools/ate.py EST GT [--T-est-gt 16 numbers] [--max-dt 0.02] [--skip-first-s S] [--rpe-s 1 10]
                            [--align se3|first|none] [--json out.json] [--plot out.png]

EST, GT: TUM files (t x y z qx qy qz qw) or Newer College ground truth CSV (#sec,nsec,x,y,z,qx,qy,qz,qw).
--T-est-gt: the GT body in the EST body frame (row-major 4x4), so each estimated pose is moved to the GT body before
comparison: T_w_gt = T_w_est T_est_gt (FAST-LIO estimates the IMU; Newer College's ground truth is the base frame).
Association: each GT pose with the nearest EST pose within --max-dt (no interpolation of GT; EST is interpolated
linearly in position and by slerp in rotation when --interp).
Alignment: se3 (Umeyama, no scale, over all associated positions: the usual "ATE" of evo_ape -a), first (the first
associated pose), none. ATE: translation RMSE / mean / median / max of the aligned positions, plus the rotation
error. RPE: for each delta (seconds), the relative motion error over all pairs that far apart (translation m,
rotation deg); alignment-free.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np


def quat_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([x, y, z, w])


def load(path: Path):
    """-> (t[N], T[N,4,4]) sorted by t."""
    rows = []
    for line in Path(path).read_text().splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        v = [float(x) for x in s.replace(",", " ").split()]
        if len(v) == 9:  # Newer College: sec, nsec, x y z qx qy qz qw
            v = [v[0] + v[1] * 1e-9] + v[2:]
        if len(v) != 8:
            raise ValueError(f"{path}: a line with {len(v)} numbers (8: TUM, 9: sec nsec ...)")
        rows.append(v)
    a = np.array(sorted(rows))
    T = np.repeat(np.eye(4)[None], len(a), 0)
    for i, r in enumerate(a):
        T[i, :3, :3], T[i, :3, 3] = quat_R(r[4:8]), r[1:4]
    return a[:, 0], T


def rot_angle(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def slerp_R(R0, R1, a):
    dR = R0.T @ R1
    ang = math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2)))
    if ang < 1e-9:
        return R0
    axis = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2 * math.sin(ang))
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    th = a * ang
    return R0 @ (np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K)


def associate(tg, te, Te, max_dt, interp):
    """For each GT stamp, the EST pose at it: nearest within max_dt, or interpolated between neighbours."""
    ig, out = [], []
    for i, t in enumerate(tg):
        k = int(np.searchsorted(te, t))
        if interp and 0 < k < len(te) and te[k] - te[k - 1] <= 2 * max_dt + 0.2:
            a = (t - te[k - 1]) / (te[k] - te[k - 1])
            T = np.eye(4)
            T[:3, 3] = (1 - a) * Te[k - 1][:3, 3] + a * Te[k][:3, 3]
            T[:3, :3] = slerp_R(Te[k - 1][:3, :3], Te[k][:3, :3], a)
            if min(t - te[k - 1], te[k] - t) <= max(max_dt, 0.2):
                ig.append(i), out.append(T)
            continue
        c = [j for j in (k - 1, k) if 0 <= j < len(te)]
        if not c:
            continue
        j = min(c, key=lambda j: abs(te[j] - t))
        if abs(te[j] - t) <= max_dt:
            ig.append(i), out.append(Te[j])
    return np.array(ig, int), np.array(out)


def umeyama(src, dst):
    """R, t minimising |dst - (R src + t)| (no scale)."""
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    S = np.eye(3)
    if np.linalg.det(Vt.T @ U.T) < 0:
        S[2, 2] = -1
    R = Vt.T @ S @ U.T
    return R, md - R @ ms


def evaluate(est, gt, T_est_gt=None, max_dt=0.02, skip_first_s=0.0, rpe_s=(1.0, 10.0), align="se3", interp=False):
    te, Te = est
    tg, Tg = gt
    if T_est_gt is not None:
        Te = Te @ T_est_gt
    keep = tg >= tg[0] + skip_first_s
    tg, Tg = tg[keep], Tg[keep]
    ig, Ta = associate(tg, te, Te, max_dt, interp)
    if len(ig) < 3:
        raise ValueError(f"only {len(ig)} poses associated: are the clocks the same? EST {te[0]:.2f}..{te[-1]:.2f}, "
                         f"GT {tg[0]:.2f}..{tg[-1]:.2f}")
    G = Tg[ig]
    pe, pg = Ta[:, :3, 3], G[:, :3, 3]
    if align == "se3":
        R, t = umeyama(pe, pg)
    elif align == "first":
        A = G[0] @ np.linalg.inv(Ta[0])
        R, t = A[:3, :3], A[:3, 3]
    else:
        R, t = np.eye(3), np.zeros(3)
    pa = pe @ R.T + t
    e = np.linalg.norm(pa - pg, axis=1)
    er = np.array([rot_angle(G[k][:3, :3].T @ (R @ Ta[k][:3, :3])) for k in range(len(ig))])
    out = {"associated": int(len(ig)), "gt_poses": int(len(tg)), "est_poses": int(len(te)),
           "coverage": float(len(ig) / len(tg)), "duration_s": float(tg[ig[-1]] - tg[ig[0]]),
           "gt_length_m": float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1))), "align": align,
           "ate": {"rmse_m": float(np.sqrt(np.mean(e ** 2))), "mean_m": float(e.mean()), "median_m": float(np.median(e)),
                   "max_m": float(e.max()), "std_m": float(e.std()), "rot_rmse_deg": float(np.sqrt(np.mean(er ** 2)))},
           "rpe": {}}
    tt = tg[ig]
    for d in rpe_s:
        et, eR = [], []
        j = 0
        for i in range(len(ig)):
            while j < len(ig) and tt[j] - tt[i] < d:
                j += 1
            if j >= len(ig):
                break
            if tt[j] - tt[i] > d + 0.5:
                continue
            dg = np.linalg.inv(G[i]) @ G[j]
            de = np.linalg.inv(Ta[i]) @ Ta[j]
            E = np.linalg.inv(dg) @ de
            et.append(np.linalg.norm(E[:3, 3])), eR.append(rot_angle(E[:3, :3]))
        if et:
            et, eR = np.array(et), np.array(eR)
            out["rpe"][f"{d:g}s"] = {"pairs": int(len(et)), "trans_rmse_m": float(np.sqrt(np.mean(et ** 2))),
                                    "trans_mean_m": float(et.mean()), "rot_rmse_deg": float(np.sqrt(np.mean(eR ** 2)))}
    out["_aligned"] = (tt, pa, pg, e)
    return out


def plot(res, path, title=""):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    tt, pa, pg, e = res["_aligned"]
    fig, ax = plt.subplots(1, 2, figsize=(12, 5))
    ax[0].plot(pg[:, 0], pg[:, 1], "k-", lw=1.5, label="ground truth")
    ax[0].plot(pa[:, 0], pa[:, 1], "-", color="#2563eb", lw=1, label="estimate (aligned)")
    ax[0].set_aspect("equal"), ax[0].legend(), ax[0].set_xlabel("x (m)"), ax[0].set_ylabel("y (m)")
    ax[0].set_title(title)
    ax[1].plot(tt - tt[0], e, color="#dc2626", lw=1)
    ax[1].set_xlabel("s"), ax[1].set_ylabel("position error (m)")
    ax[1].set_title(f"ATE RMSE {res['ate']['rmse_m']:.3f} m, max {res['ate']['max_m']:.3f} m")
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("est"), ap.add_argument("gt")
    ap.add_argument("--T-est-gt", type=float, nargs=16, help="GT body in the EST body frame, row-major 4x4")
    ap.add_argument("--max-dt", type=float, default=0.02)
    ap.add_argument("--interp", action="store_true", help="interpolate EST at the GT stamps")
    ap.add_argument("--skip-first-s", type=float, default=0.0)
    ap.add_argument("--rpe-s", type=float, nargs="*", default=[1.0, 10.0])
    ap.add_argument("--align", choices=("se3", "first", "none"), default="se3")
    ap.add_argument("--json"), ap.add_argument("--plot")
    a = ap.parse_args(argv)
    T = np.array(a.T_est_gt).reshape(4, 4) if a.T_est_gt else None
    r = evaluate(load(a.est), load(a.gt), T, a.max_dt, a.skip_first_s, a.rpe_s, a.align, a.interp)
    if a.plot:
        plot(r, a.plot, Path(a.est).parent.name)
    r.pop("_aligned")
    r.update({"est": str(a.est), "gt": str(a.gt), "T_est_gt": T.tolist() if T is not None else None,
              "max_dt": a.max_dt, "interp": a.interp, "skip_first_s": a.skip_first_s})
    s = json.dumps(r, indent=1)
    if a.json:
        Path(a.json).write_text(s)
    print(s)


if __name__ == "__main__":
    sys.exit(main())
