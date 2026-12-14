"""Write pgfplots data tables for the IEEE Access figures from results/*.json (numpy only)."""
import json, math
from pathlib import Path
import numpy as np
H = Path(__file__).resolve().parent; R = H.parent / "results"; D = H / "data"; D.mkdir(exist_ok=True)
s = json.load(open(R / "e2_summary.json"))
BI = [0.0, 0.25, 0.5, 1.0, 2.0, 4.0]
com = [c for c in s["cells"] if c["twist"] == "commanded"]
# (a) S1 gain vs bias per loss level (L=4, s=0.5, mapped obstacles)
for p in [0.0, 0.2, 0.4, 0.6]:
    rows = sorted([c for c in com if c["p"] == p and c["L"] == 4.0 and c["scale"] == 0.5 and not c["open_arena"]],
                  key=lambda c: c["bias_deg"])
    with open(D / f"s1_p{int(p*10)}.dat", "w") as f:
        f.write("idx bias gain lo hi\n")
        for c in rows:
            f.write(f"{BI.index(c['bias_deg'])} {c['bias_deg']} {100*c['gain']:.2f} {100*(c['gain']-c['ci'][0]):.2f} {100*(c['ci'][1]-c['gain']):.2f}\n")
# CA commanded vs realized at p=0.6
for tw in ["commanded", "realized"]:
    rows = sorted([c for c in s["cells"] if c["twist"] == tw and c["p"] == 0.6 and c["L"] == 4.0 and c["scale"] == 0.5
                   and not c["open_arena"]], key=lambda c: c["bias_deg"])
    with open(D / f"ca_{tw}.dat", "w") as f:
        f.write("idx bias gain\n")
        for c in rows: f.write(f"{BI.index(c['bias_deg'])} {c['bias_deg']} {100*c['gain_ca']:.2f}\n")
# (b) gain vs rho, finite rho only, tagged by slice
def slice_of(c):
    if c["open_arena"]: return "s3"
    if c["L"] != 4.0: return "s2"
    return "s1"
for sl in ["s1", "s2", "s3"]:
    with open(D / f"rho_{sl}.dat", "w") as f:
        f.write("rho gain lo hi\n")
        for c in com:
            if math.isfinite(c["rho"]) and slice_of(c) == sl:
                f.write(f"{c['rho']:.4f} {100*c['gain']:.2f} {100*(c['gain']-c['ci'][0]):.2f} {100*(c['ci'][1]-c['gain']):.2f}\n")
# E1 tuning
fz = json.load(open(R / "e1_frozen.json"))
for name, key in [("apf", "all_apf"), ("fil", "all_filter")]:
    with open(D / f"e1tune_{name}.dat", "w") as f, open(D / f"e1tune_{name}_degen.dat", "w") as g:
        f.write("free held near\n"); g.write("free held near\n")
        for r in fz[key]:
            out = g if r["cfg"].get("r_safe") == 0.05 else f
            out.write(f"{r['free']:.2f} {r['held']:.2f} {r['rmse_near_median']:.3f}\n")
for name, key in [("apf", "apf_tuning"), ("fil", "filter_tuning")]:
    r = fz[key]
    open(D / f"e1sel_{name}.dat", "w").write(f"free held near\n{r['free']:.2f} {r['held']:.2f} {r['rmse_near_median']:.3f}\n")
# E1 test: per obstacle count, mean over formations
e1 = json.load(open(R / "e1_summary.json"))
for role in ["apf_tuned", "filter_tuned", "filter_implemented", "apf_k006"]:
    t = e1["table"][role]
    with open(D / f"e1test_{role}.dat", "w") as f:
        f.write("n held free ctime\n")
        for n in [1, 2, 3]:
            a, b = t[f"triangle_{n}"], t[f"Y_{n}"]
            f.write(f"{n} {(a['held']+b['held'])/2:.2f} {(a['free']+b['free'])/2:.2f} {(a['contact_time']+b['contact_time'])/2:.3f}\n")
print(sorted(p.name for p in D.iterdir()))
