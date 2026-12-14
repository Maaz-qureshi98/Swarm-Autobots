"""E1b (PROTOCOL_v2.md): obstacle comparison with twelve valid settings per method.
  python3 e1b_obstacle.py tune | select | test
Reuses the E1 selection and summary code unchanged."""
import sys, json
from pathlib import Path
from harness import run_jobs, load
from e1_obstacle import COND, BASE, APF, summarize, select

HERE = Path(__file__).resolve().parent
TUNE = HERE / "results" / "e1b_tune"
TEST = HERE / "results" / "e1b_test"
FROZEN = HERE / "results" / "e1b_frozen.json"
FIL = [dict(method="lpsi_pred", lam=lam, r_safe=rs, plane=pl)
       for lam in [0.10, 0.25, 0.50] for rs in [0.10, 0.15] for pl in [False, True]]

if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "tune":
        J = [{**BASE, **cfg, "tag": "E1btune", "seed": 1102, "E": 100, "form": f, "n_unknown": n}
             for cfg in APF + FIL for f, n in COND]
        print(len(J), "tuning jobs", flush=True); run_jobs(J, TUNE, procs=9)
    elif cmd == "select":
        res = load(TUNE)
        ra, rf = summarize(res, APF), summarize(res, FIL)
        sa, sf = select(ra), select(rf)
        FROZEN.write_text(json.dumps(dict(apf=sa["cfg"], filter=sf["cfg"], apf_tuning=sa, filter_tuning=sf,
                                          all_apf=ra, all_filter=rf), indent=1))
        print("frozen:", json.dumps(dict(apf=sa, filter=sf), indent=1))
    elif cmd == "test":
        if not FROZEN.exists():
            sys.exit("e1b_frozen.json missing: run select first")
        fz = json.loads(FROZEN.read_text())
        cfgs = [dict(fz["apf"], role="apf_tuned"), dict(fz["filter"], role="filter_tuned")]
        J = [{**BASE, **c, "tag": "E1btest", "seed": 3027, "E": 200, "form": f, "n_unknown": n}
             for c in cfgs for f, n in COND]
        print(len(J), "test jobs", flush=True); run_jobs(J, TEST, procs=9)
