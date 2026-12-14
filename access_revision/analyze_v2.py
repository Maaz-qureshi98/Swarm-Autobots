"""Analysis for E1b and E3 against PROTOCOL_v2.md.
  python3 analyze_v2.py e1b  -> results/e1b_summary.json
  python3 analyze_v2.py e3   -> results/e3_summary.json"""
import sys, json, math
from pathlib import Path
from collections import defaultdict
import numpy as np
from harness import load
from analyze import spearman, gain_ci, boot_diff
import e1_obstacle as E

RES = Path(__file__).resolve().parent / "results"
DEG = math.pi / 180


def e1b():
    fz = json.loads((RES / "e1b_frozen.json").read_text())
    rs = load(RES / "e1b_test")
    by = {}
    for role, cfg in {"apf_tuned": fz["apf"], "filter_tuned": fz["filter"]}.items():
        by[role] = {c: [r for r in rs if E.key(r["job"]) == E.key(cfg) and (r["job"]["form"], r["job"]["n_unknown"]) == c][0]
                    for c in E.COND}
    def arr(role, ep):
        o = []
        for c in E.COND:
            m = by[role][c]["metrics"]
            o.append(100 * np.array(m["success"], float) if ep == "held" else 100 * (np.array(m["collisions"]) == 0).astype(float))
        return o
    rng = np.random.default_rng(3202)
    prim = {ep: boot_diff(arr("apf_tuned", ep), arr("filter_tuned", ep), rng) for ep in ["held", "free"]}
    table = {}
    for role in by:
        rows = {}
        for c in E.COND:
            r = by[role][c]; m = r["metrics"]
            rows[f"{c[0]}_{c[1]}"] = dict(held=100 * np.mean(m["success"]), free=100 * np.mean(np.array(m["collisions"]) == 0),
                                          reach=100 * np.mean(m["reached"]), contact_time=float(np.mean(m["contact_time"])),
                                          goal_time=float(np.nanmedian(np.array(m["goal_time"], float))),
                                          rmse_gt=float(np.median(m["rmse_gt"])))
        rows["mean"] = {k: float(np.mean([rows[c][k] for c in rows])) for k in next(iter(rows.values()))}
        table[role] = rows
    tune = dict(apf=[(r["cfg"], round(r["held"], 1), round(r["free"], 1)) for r in fz["all_apf"]],
                filter=[(r["cfg"], round(r["held"], 1), round(r["free"], 1)) for r in fz["all_filter"]])
    s = dict(frozen=dict(apf=fz["apf"], filter=fz["filter"]),
             primary={k: dict(diff=v[0], ci=v[1], p=v[2]) for k, v in prim.items()}, table=table, tuning=tune)
    (RES / "e1b_summary.json").write_text(json.dumps(s, indent=1, default=float))
    return s


def e3():
    rs = load(RES / "e3")
    cells = defaultdict(lambda: defaultdict(dict))
    for r in rs:
        j = r["job"]
        cells[(j["setting"], j["bias_deg"], j["p_loss"])][j["method"]][j["form"]] = r
    rng = np.random.default_rng(3301)
    out = []
    for ck in sorted(cells, key=str):
        setting, b, p = ck
        M = cells[ck]
        forms = sorted(M["lpsi_pred"])
        ct = [np.array(M["lpsi_pred"][f]["metrics"]["rmse_gt"]) for f in forms]
        zo = [np.array(M["lpsi_zoh"][f]["metrics"]["rmse_gt"]) for f in forms]
        g, ci = gain_ci(ct, zo, rng)
        runs = [M[m][f] for m in ("lpsi_pred", "lpsi_zoh") for f in forms]
        vc = runs[0]["job"].get("v_cruise") or 0.2
        Et = float(np.mean([np.mean(r["inst"]["mean_age"]) for r in runs]))
        wr = float(np.mean([np.mean(r["inst"]["w_rms"]) for r in runs]))
        D = float(np.mean([np.mean(r["inst"]["path_len"]) for r in runs]))
        q = float(np.mean([r["qbar"] for r in runs]))
        S = (vc + q * wr) * Et; H = math.sqrt(2) * b * DEG * (D / 2 + q)
        out.append(dict(setting=setting, bias_deg=b, p=p, v_c=vc, E_tau=Et, w_rms=wr, D=D, qbar=q, rho=S / H,
                        gain=g, ci=ci, reach_ct=float(np.mean([np.mean(M["lpsi_pred"][f]["metrics"]["reached"]) for f in forms]))))
    rho = [r["rho"] for r in out]; gain = [r["gain"] for r in out]
    sp = spearman(rho, gain)
    T1 = "PASS" if sp >= 0.7 else ("WEAK" if sp >= 0.5 else "FAIL")
    bands = {}
    for name, lo, hi in [("lt0.3", 0, 0.3), ("0.3-1", 0.3, 1), ("gt1", 1, 1e9)]:
        g = [r["gain"] for r in out if lo <= r["rho"] < hi]
        bands[name] = dict(n=len(g), median=float(np.median(g)) if g else None,
                           min=float(min(g)) if g else None, max=float(max(g)) if g else None)
    med = [bands[k]["median"] for k in ("lt0.3", "0.3-1", "gt1") if bands[k]["median"] is not None]
    T2 = all(a <= b for a, b in zip(med, med[1:]))
    hi = [r for r in out if r["rho"] > 1]
    T3 = float(np.mean([r["ci"][0] > 0 for r in hi])) if hi else float("nan")
    per_setting = {s: spearman([r["rho"] for r in out if r["setting"] == s], [r["gain"] for r in out if r["setting"] == s])
                   for s in sorted({r["setting"] for r in out})}
    s = dict(n_cells=len(out), spearman=sp, T1=T1, bands=bands, T2_monotone=T2, n_rho_gt1=len(hi), T3=T3,
             per_setting_spearman=per_setting, cells=out)
    (RES / "e3_summary.json").write_text(json.dumps(s, indent=1, default=float))
    return s


if __name__ == "__main__":
    s = e1b() if sys.argv[1] == "e1b" else e3()
    print(json.dumps({k: v for k, v in s.items() if k not in ("cells", "table", "tuning")}, indent=1, default=float))
