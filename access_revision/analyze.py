"""Analysis for E0/E2 and E1 against the pre-set criteria in PROTOCOL.md.
  python3 analyze.py e2    -> results/e2_summary.json
  python3 analyze.py e1    -> results/e1_summary.json
"""
import sys, json, math
from pathlib import Path
from collections import defaultdict
import numpy as np
from harness import load

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
DEG = math.pi / 180
VC = 0.2


def avg_rank(x):
    x = np.asarray(x, float)
    order = np.argsort(x, kind="mergesort")
    r = np.empty(len(x))
    xs = x[order]
    i = 0
    while i < len(x):
        j = i
        while j + 1 < len(x) and xs[j + 1] == xs[i]:
            j += 1
        r[order[i:j + 1]] = (i + j) / 2 + 1
        i = j + 1
    return r


def spearman(a, b):
    ra, rb = avg_rank(a), avg_rank(b)
    return float(np.corrcoef(ra, rb)[0, 1])


def gain_ci(ct, zoh, rng, draws=4000):
    """ct, zoh: lists (one per formation) of paired per-mission RMSE arrays."""
    est = 1 - np.mean([np.median(c) for c in ct]) / np.mean([np.median(z) for z in zoh])
    boots = np.empty(draws)
    for b in range(draws):
        num = den = 0.0
        for c, z in zip(ct, zoh):
            idx = rng.integers(0, len(c), len(c))
            num += np.median(c[idx]); den += np.median(z[idx])
        boots[b] = 1 - num / den
    return float(est), [float(q) for q in np.quantile(boots, [.025, .975])]


def e2():
    rs = load(RES / "e2")
    cells = defaultdict(lambda: defaultdict(dict))
    for r in rs:
        j = r["job"]
        ck = (j["twist"], j["bias_deg"], j["p_loss"], j["burst"], j.get("scale", 0.5), j.get("n_obs"))
        cells[ck][j["method"]][j["form"]] = r
    rng = np.random.default_rng(3101)
    out = []
    for ck in sorted(cells, key=str):
        twist, b, p, L, s, nobs = ck
        M = cells[ck]
        forms = sorted(M["lpsi_pred"])
        ct = [np.array(M["lpsi_pred"][f]["metrics"]["rmse_gt"]) for f in forms]
        zo = [np.array(M["lpsi_zoh"][f]["metrics"]["rmse_gt"]) for f in forms]
        g, ci = gain_ci(ct, zo, rng)
        row = dict(twist=twist, bias_deg=b, p=p, L=L, scale=s, open_arena=nobs == 0, forms=forms,
                   gain=g, ci=ci, rmse_ct=float(np.mean([np.median(c) for c in ct])),
                   rmse_zoh=float(np.mean([np.median(z) for z in zo])))
        if "lpsi_ca" in M:
            ca = [np.array(M["lpsi_ca"][f]["metrics"]["rmse_gt"]) for f in forms]
            row["gain_ca"], row["ci_ca"] = gain_ci(ca, zo, rng)
        runs = [M[m][f] for m in ("lpsi_pred", "lpsi_zoh") for f in forms]
        Et = float(np.mean([np.mean(r["inst"]["mean_age"]) for r in runs]))
        wr = float(np.mean([np.mean(r["inst"]["w_rms"]) for r in runs]))
        D = float(np.mean([np.mean(r["inst"]["path_len"]) for r in runs]))
        q = float(np.mean([r["qbar"] for r in runs]))
        S = (VC + q * wr) * Et
        H = math.sqrt(2) * b * DEG * (D / 2 + q)
        row.update(E_tau=Et, w_rms=wr, D=D, qbar=q, S=S, H=H, rho=(S / H if H > 0 else math.inf),
                   reach_ct=float(np.mean([np.mean(M["lpsi_pred"][f]["metrics"]["reached"]) for f in forms])))
        out.append(row)
    # primary test on unique commanded cells
    com = [r for r in out if r["twist"] == "commanded"]
    rho = [r["rho"] for r in com]; gain = [r["gain"] for r in com]
    sp = spearman(rho, gain)
    hi = [r for r in com if r["rho"] > 1]
    frac = float(np.mean([r["ci"][0] > 0 for r in hi])) if hi else float("nan")
    verdict = "PASS" if (sp >= 0.70 and frac >= 0.80) else ("AMBIGUOUS" if 0.50 <= sp < 0.70 else "FAIL")
    sec = dict(neg_bias=spearman([-r["bias_deg"] for r in com], gain),
               loss=spearman([r["p"] for r in com], gain),
               E_tau=spearman([r["E_tau"] for r in com], gain))
    e0 = {}
    for b in [0.25, 0.5]:
        rr = {r["twist"]: r for r in out if r["bias_deg"] == b and r["p"] == 0.6 and r["L"] == 4.0
              and r["scale"] == 0.5 and not r["open_arena"]}
        e0[str(b)] = dict(realized=(rr["realized"]["gain"], rr["realized"]["ci"]),
                          commanded=(rr["commanded"]["gain"], rr["commanded"]["ci"]),
                          ratio=rr["commanded"]["gain"] / rr["realized"]["gain"])
    e0_rule = "commanded headline" if any(v["ratio"] < 2 / 3 for v in e0.values()) else "no change"
    gate_cell = e0["0.25"]["commanded"]
    summary = dict(n_cells_commanded=len(com), spearman_rho_gain=sp, n_rho_gt1=len(hi),
                   frac_rho_gt1_ci_pos=frac, verdict=verdict, secondary_spearman=sec,
                   e0=e0, e0_rule=e0_rule, gate_ct_gain_ci_includes_zero=gate_cell[1][0] <= 0, cells=out)
    (RES / "e2_summary.json").write_text(json.dumps(summary, indent=1, default=float))
    return summary


def boot_diff(a_list, b_list, rng, draws=4000):
    """Stratified paired bootstrap of mean(a - b) over conditions; a,b: per-condition arrays."""
    est = float(np.mean([np.mean(a - b) for a, b in zip(a_list, b_list)]))
    bs = np.empty(draws)
    for k in range(draws):
        v = []
        for a, b in zip(a_list, b_list):
            idx = rng.integers(0, len(a), len(a))
            v.append(np.mean(a[idx] - b[idx]))
        bs[k] = np.mean(v)
    p = float(min(1.0, 2 * min(np.mean(bs <= 0), np.mean(bs >= 0))))
    return est, [float(q) for q in np.quantile(bs, [.025, .975])], p


def e1():
    import e1_obstacle as E
    fz = json.loads((RES / "e1_frozen.json").read_text())
    rs = load(RES / "e1_test")
    roles = {"apf_tuned": fz["apf"], "filter_tuned": fz["filter"],
             "filter_implemented": dict(method="lpsi_pred", lam=0.25, r_safe=0.10, plane=False),
             "apf_k006": dict(method="pred_apf_recovery", apf_k=0.06, apf_r0=0.35)}
    by = {}
    for role, cfg in roles.items():
        by[role] = {}
        for f, n in E.COND:
            m = [r for r in rs if E.key(r["job"]) == E.key(cfg) and r["job"]["form"] == f and r["job"]["n_unknown"] == n]
            assert len(m) >= 1, (role, f, n)
            by[role][(f, n)] = m[0]
    def arr(role, metric):
        out = []
        for c in E.COND:
            r = by[role][c]
            if metric == "held":
                out.append(100 * np.array(r["metrics"]["success"]))
            elif metric == "free":
                out.append(100 * (np.array(r["metrics"]["collisions"]) == 0).astype(float))
            else:
                out.append(np.array(r["metrics"][metric], float))
        return out
    rng = np.random.default_rng(3102)
    prim = {}
    for ep in ["held", "free"]:
        prim[ep] = boot_diff(arr("apf_tuned", ep), arr("filter_tuned", ep), rng)
    # Holm over the two endpoints
    ps = sorted(((v[2], k) for k, v in prim.items()))
    holm = {}
    for i, (p, k) in enumerate(ps):
        adj = min(1.0, max(p * (len(ps) - i), max([holm[kk] for kk in holm] or [0])))
        holm[k] = adj
    table = {}
    for role in roles:
        rows = {}
        for f, n in E.COND:
            r = by[role][(f, n)]; m = r["metrics"]
            rows[f"{f}_{n}"] = dict(held=100 * np.mean(m["success"]), free=100 * np.mean(np.array(m["collisions"]) == 0),
                                    reach=100 * np.mean(m["reached"]), contact_time=float(np.mean(m["contact_time"])),
                                    goal_time=float(np.nanmedian(np.array(m["goal_time"], float))),
                                    rmse_gt=float(np.median(m["rmse_gt"])),
                                    rmse_near=float(np.nanmedian(np.array(r["inst"]["rmse_near"], float))))
        rows["mean"] = {k: float(np.mean([rows[c][k] for c in rows])) for k in next(iter(rows.values()))}
        table[role] = rows
    summary = dict(frozen=dict(apf=fz["apf"], filter=fz["filter"]),
                   primary={k: dict(diff=v[0], ci=v[1], p=v[2], p_holm=holm[k]) for k, v in prim.items()},
                   table=table)
    (RES / "e1_summary.json").write_text(json.dumps(summary, indent=1, default=float))
    return summary


if __name__ == "__main__":
    s = e2() if sys.argv[1] == "e2" else e1()
    print(json.dumps({k: v for k, v in s.items() if k not in ("cells", "table")}, indent=1, default=float))
