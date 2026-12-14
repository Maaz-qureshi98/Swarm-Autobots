"""E1 obstacle-response comparison (see PROTOCOL.md).
  python3 e1_obstacle.py tune     # tuning set, seed 1101
  python3 e1_obstacle.py select   # applies the frozen selection rule -> results/e1_frozen.json
  python3 e1_obstacle.py test     # held-out test set, seed 2027; refuses to run without e1_frozen.json
"""
import sys, json
from pathlib import Path
import numpy as np
from harness import run_jobs, load

HERE = Path(__file__).resolve().parent
TUNE = HERE / "results" / "e1_tune"
TEST = HERE / "results" / "e1_test"
FROZEN = HERE / "results" / "e1_frozen.json"
COND = [(f, n) for f in ["triangle", "Y"] for n in [1, 2, 3]]
BASE = dict(radius=0.142, p_loss=0.2, burst=4.0, twist="commanded")

APF = [dict(method="pred_apf_recovery", apf_k=k, apf_r0=r0)
       for k in [0.02, 0.04, 0.06, 0.10, 0.15, 0.20] for r0 in [0.25, 0.35]]
FIL = [dict(method="lpsi_pred", lam=lam, r_safe=rs, plane=pl)
       for lam in [0.10, 0.25, 0.50] for rs in [0.05, 0.10] for pl in [False, True]]


def key(cfg):
    return json.dumps({k: cfg[k] for k in sorted(cfg) if k in
                       ("method", "apf_k", "apf_r0", "lam", "r_safe", "plane")}, sort_keys=True)


def summarize(results, cfgs):
    rows = []
    for cfg in cfgs:
        rs = [r for r in results if key(r["job"]) == key(cfg)]
        assert len(rs) == len(COND), (cfg, len(rs))
        held = np.mean([100 * np.mean(r["metrics"]["success"]) for r in rs])
        free = np.mean([100 * np.mean(np.array(r["metrics"]["collisions"]) == 0) for r in rs])
        near = np.mean([np.nanmedian(r["inst"]["rmse_near"]) for r in rs])
        gt = np.mean([np.median(r["metrics"]["rmse_gt"]) for r in rs])
        rows.append(dict(cfg=cfg, held=held, free=free, rmse_near_median=near, rmse_gt_median=gt))
    return rows


def select(rows):
    best = rows[0]
    for r in rows[1:]:                      # rows are in protocol order; earlier wins final ties
        if r["held"] > best["held"] + 0.5:
            best = r
        elif abs(r["held"] - best["held"]) <= 0.5 and r["free"] > best["free"]:
            best = r
    return best


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "tune":
        J = [{**BASE, **cfg, "tag": "E1tune", "seed": 1101, "E": 100, "form": f, "n_unknown": n}
             for cfg in APF + FIL for f, n in COND]
        print(len(J), "tuning jobs", flush=True)
        run_jobs(J, TUNE, procs=8)
    elif cmd == "select":
        res = load(TUNE)
        ra, rf = summarize(res, APF), summarize(res, FIL)
        sa, sf = select(ra), select(rf)
        FROZEN.write_text(json.dumps(dict(apf=sa["cfg"], filter=sf["cfg"],
                                          apf_tuning=sa, filter_tuning=sf,
                                          all_apf=ra, all_filter=rf), indent=1))
        print("frozen:", json.dumps(dict(apf=sa, filter=sf), indent=1))
    elif cmd == "test":
        if not FROZEN.exists():
            sys.exit("e1_frozen.json missing: run select first")
        fz = json.loads(FROZEN.read_text())
        cfgs = [dict(fz["apf"], role="apf_tuned"), dict(fz["filter"], role="filter_tuned"),
                dict(method="lpsi_pred", lam=0.25, r_safe=0.10, plane=False, role="filter_implemented"),
                dict(method="pred_apf_recovery", apf_k=0.06, apf_r0=0.35, role="apf_k006")]
        J = [{**BASE, **c, "tag": "E1test", "seed": 2027, "E": 200, "form": f, "n_unknown": n} for c in cfgs for f, n in COND]
        print(len(J), "test jobs", flush=True)
        run_jobs(J, TEST, procs=8)
