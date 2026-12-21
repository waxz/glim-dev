#!/usr/bin/env python3
"""Run a reference (lio_ref, glim_ref) on a LID1 recording and score it against ground truth (docs/lio_design.md, L1, L5).

    python lio/tools/eval_ref.py REC.lid GT.csv --config CFG --out DIR [--kind fastlio|glim] [--bin BIN] [--loader loader3d]
                                 [--speed 0] [--no-lever-arm] [--skip-first-s 0] [--runs 1]

--kind fastlio (default): lio_ref's fast_lio_fastmq, CFG a YAML; one trajectory, traj.tum. --kind glim: glim_ref's
glim_fastmq, CFG a GLIM configuration directory; two trajectories from GLIM's save: "odom" (dump/odom_imu.txt, the
odometry alone) and "traj" (dump/traj_imu.txt, after the global optimisation); both IMU body poses.

The front end and loader3d run over fastmq under a private prefix; with --speed 0 the loader waits for the front end
(back-pressure), so every scan is processed, as offline. The front end estimates the IMU body; the ground truth is
the recording's base frame, so each estimated pose is moved to the base with T_imu_base = T_base_imu^-1 from the
recording's metadata (--no-lever-arm: compare the IMU directly). Writes DIR/result.json (the front end's and the
loader's summaries, ATE / RPE from ate.py (the estimate interpolated at the GT stamps: FAST-LIO stamps a pose at the
latest kept point, which moves from scan to scan), the diagnostics' flag counts) and DIR/ate.png; with --runs N, N runs
in DIR/run<k>/ and whether their trajectories are byte-identical.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402
import lid  # noqa: E402


def last_json(text):
    for line in reversed(text.splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    return None


KINDS = {"fastlio": {"bin": Path.home() / "dev/lio_ref/build/bin/fast_lio_fastmq", "trajs": {"traj": "traj.tum"}},
         "glim": {"bin": Path.home() / "dev/glim_ref/build/bin/glim_fastmq",
                  "trajs": {"odom": "dump/odom_imu.txt", "traj": "dump/traj_imu.txt"}}}


def run_once(rec, cfg, out, binary, loader, speed, prefix, kind="fastlio"):
    out.mkdir(parents=True, exist_ok=True)
    for t in [f"{prefix}.{x}" for x in ("meta", "lidar", "imu", "odom", "ctl")] + [f"{prefix}_ref.{x}" for x in ("odom", "scan", "diag")]:
        try:
            os.unlink("/dev/shm/" + t.lstrip("/"))
        except OSError:
            pass
    with open(out / "lio_ref.log", "w") as log:
        cmd = [str(binary), "--config", str(cfg), "--prefix", prefix, "--out", str(out)]
        if kind == "fastlio":
            cmd += ["--pub", prefix + "_ref"]
        fe = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=log, text=True)
        time.sleep(0.5)
        t0 = time.time()
        ld = subprocess.run([str(loader), str(rec), "--prefix", prefix, "--speed", f"{speed:g}"], capture_output=True, text=True)
        fe_out, _ = fe.communicate(timeout=3600)
    trajs = KINDS[kind]["trajs"]
    return {"front_end": last_json(fe_out), "loader": last_json(ld.stdout), "wall_s": time.time() - t0,
            "traj_sha1": {k: hashlib.sha1((out / f).read_bytes()).hexdigest() for k, f in trajs.items()}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("rec"), ap.add_argument("gt")
    ap.add_argument("--config", required=True), ap.add_argument("--out", required=True)
    ap.add_argument("--kind", choices=tuple(KINDS), default="fastlio")
    ap.add_argument("--bin", help="default: the kind's binary in ~/dev/lio_ref or ~/dev/glim_ref")
    ap.add_argument("--loader", default=str(HERE.parent / "build" / "loader3d"))
    ap.add_argument("--speed", type=float, default=0.0)
    ap.add_argument("--no-lever-arm", action="store_true")
    ap.add_argument("--skip-first-s", type=float, default=0.0)
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--max-dt", type=float, default=0.02)
    ap.add_argument("--nearest", action="store_true", help="nearest pose within --max-dt, not interpolated at the GT stamps")
    a = ap.parse_args(argv)
    out = Path(a.out)
    meta = lid.LidFile(a.rec).meta
    Tbi = (meta.get("extrinsics") or {}).get("T_base_imu")
    T_est_gt = None if (a.no_lever_arm or Tbi is None) else np.linalg.inv(np.asarray(Tbi, float).reshape(4, 4))
    runs = []
    for k in range(a.runs):
        d = out if a.runs == 1 else out / f"run{k}"
        runs.append(run_once(Path(a.rec), Path(a.config), d, a.bin or KINDS[a.kind]["bin"], a.loader, a.speed,
                             f"lioev{os.getpid()}", a.kind))
    gt = ate.load(Path(a.gt))
    acc, per_run = {}, []
    for k in range(a.runs):  # every run scored: runs of a multi-threaded / GPU reference need not be identical
        d = out if a.runs == 1 else out / f"run{k}"
        sc = {}
        for name, f in KINDS[a.kind]["trajs"].items():
            r = ate.evaluate(ate.load(d / f), gt, T_est_gt, a.max_dt, a.skip_first_s, interp=not a.nearest)
            if k == 0:
                ate.plot(r, out / ("ate.png" if name == "traj" else f"ate_{name}.png"),
                         f"{Path(a.rec).stem} · {Path(a.config).name} · {name}")
            r.pop("_aligned")
            sc[name] = r
        per_run.append({n: {"ate_rmse_m": r["ate"]["rmse_m"], "rpe_10s_m": r["rpe"].get("10s", {}).get("trans_rmse_m")}
                        for n, r in sc.items()})
        if k == 0:
            acc = sc
    shas = [json.dumps(x["traj_sha1"], sort_keys=True) for x in runs]
    res = {"recording": str(a.rec), "gt": str(a.gt), "config": str(a.config), "kind": a.kind, "speed": a.speed,
           "interp": not a.nearest, "T_est_gt": None if T_est_gt is None else T_est_gt.round(9).tolist(),
           "lever_arm": T_est_gt is not None, "accuracy": acc["traj"], "runs": runs, "per_run": per_run,
           "identical": len(set(shas)) == 1}
    if len(acc) > 1:
        res["accuracy_all"] = acc
    (out / "result.json").write_text(json.dumps(res, indent=1))
    fe = runs[0]["front_end"] or {}
    summary = {n: {"ate_rmse_m": r["ate"]["rmse_m"], "ate_max_m": r["ate"]["max_m"], "rot_rmse_deg": r["ate"]["rot_rmse_deg"],
                   "rpe": r["rpe"], "coverage": r["coverage"]} for n, r in acc.items()}
    print(json.dumps({"accuracy": summary, "gt_length_m": acc["traj"]["gt_length_m"], "front_end": fe,
                      "per_run": per_run, "identical_runs": res["identical"], "runs": a.runs}, indent=1))


if __name__ == "__main__":
    sys.exit(main())
