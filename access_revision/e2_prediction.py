"""E0 + E2 prediction slices (see PROTOCOL.md). Run: python3 e2_prediction.py"""
from pathlib import Path
from harness import run_jobs

OUT = Path(__file__).resolve().parent / "results" / "e2"
BASE = dict(tag="E2", seed=2101, E=100, radius=0.12, slip_lo=0.99, n_unknown=0)


def jobs():
    J = []
    # S1: bias x loss, ZOH/CT/CA, both twist modes (E0 is the realized-vs-commanded contrast)
    for twist in ["commanded", "realized"]:
        for b in [0.0, 0.25, 0.5, 1.0, 2.0, 4.0]:
            for p in [0.0, 0.2, 0.4, 0.6]:
                for m in ["lpsi_zoh", "lpsi_pred", "lpsi_ca"]:
                    for f in ["triangle", "Y"]:
                        J.append(dict(BASE, method=m, form=f, twist=twist, bias_deg=b, p_loss=p, burst=4.0))
    # S2: burst x loss at 0.25 deg, commanded
    for L in [1.0, 4.0, 8.0, 12.0]:
        for p in [0.2, 0.4, 0.6]:
            for m in ["lpsi_zoh", "lpsi_pred"]:
                for f in ["triangle", "Y"]:
                    J.append(dict(BASE, method=m, form=f, twist="commanded", bias_deg=0.25, p_loss=p, burst=L))
    # S3: formation extent (triangle, open arena), commanded
    for s in [0.25, 0.5, 1.0]:
        for b in [0.25, 1.0, 2.0]:
            for m in ["lpsi_zoh", "lpsi_pred"]:
                J.append(dict(BASE, tag="E2S3", method=m, form="triangle", twist="commanded", bias_deg=b,
                              p_loss=0.6, burst=4.0, scale=s, n_obs=0))
    # de-duplicate identical jobs (S2 at L=4 equals S1 cells)
    seen, U = set(), []
    for j in J:
        k = tuple(sorted(j.items()))
        if k not in seen:
            seen.add(k); U.append(j)
    return U


if __name__ == "__main__":
    J = jobs()
    print(len(J), "jobs", flush=True)
    run_jobs(J, OUT, procs=8)
