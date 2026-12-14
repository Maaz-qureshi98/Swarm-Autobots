"""Plan view of the Case 2 static Y reconstructed from the video -> ../figs/fig_case2_measured.pdf"""
import os, importlib, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
plt.rcParams.update({"font.family": "serif", "font.serif": ["STIXGeneral", "DejaVu Serif"], "mathtext.fontset": "stix",
                     "font.size": 8, "axes.linewidth": 0.5, "pdf.fonttype": 42})
ROB = {"A": "#1b1b1b", "B1": "#2F6690", "B2": "#E39B2D", "B3": "#6A994E"}
NAME = {"A": "Alpha", "B1": "Beta-1", "B2": "Beta-2", "B3": "Beta-3"}
res = {}
for sheet in (55.9, 71.1):
    os.environ["SHEET"] = str(sheet)
    import measure_case2 as m; m = importlib.reload(m)
    P = m.P; mid = (P["B2"] + P["B3"]) / 2
    res[sheet] = {k: (v - mid) / 100 for k, v in P.items()}          # metres, rear midpoint at origin
fig, ax = plt.subplots(figsize=(3.45, 2.35))
for sheet, ls in ((55.9, "-"), (71.1, "--")):
    Q = res[sheet]
    for a, b in (("A", "B1"), ("B1", "B2"), ("B1", "B3"), ("B2", "B3")):
        d = np.linalg.norm(Q[a] - Q[b])
        ax.plot([Q[a][0], Q[b][0]], [Q[a][1], Q[b][1]], ls, color="#888888", lw=0.6, zorder=1)
        if sheet == 55.9 or a != "B2":
            mx, my = (Q[a] + Q[b]) / 2
            off = {"A": (0.13, 0), "B1": (0, 0)}.get(a, (0, 0))
            if a == "B2": mx, my = mx, my - 0.07
            elif a == "B1": mx += (-0.17 if b == "B2" else 0.17)
            elif a == "A": mx += 0.15
            if sheet == 71.1: my += 0.0
    for k, v in Q.items():
        if sheet == 55.9:
            ax.add_patch(Rectangle(v - 0.1, 0.2, 0.2, color=ROB[k], zorder=3))
        else:
            ax.add_patch(Rectangle(v - 0.1, 0.2, 0.2, fill=False, ec=ROB[k], lw=0.7, ls="--", zorder=3))
Q, R = res[55.9], res[71.1]
fmt = lambda a, b: f"{np.linalg.norm(Q[a]-Q[b]):.2f}–{np.linalg.norm(R[a]-R[b]):.2f} m"
ax.text(0, -0.13, f"{np.linalg.norm(Q['B2']-Q['B3']):.2f} m", ha="center", va="top")
ax.text(-0.27, 0.27, fmt("B1", "B2"), ha="right", va="center")
ax.text(0.33, 0.27, fmt("B1", "B3"), ha="left", va="center")
ax.text(0.24, 0.68, fmt("A", "B1"), ha="left", va="center")
ax.text(Q["A"][0] - 0.14, Q["A"][1], NAME["A"], ha="right", va="center", color=ROB["A"])
ax.text(Q["B1"][0] - 0.14, Q["B1"][1], NAME["B1"], ha="right", va="center", color=ROB["B1"])
ax.text(Q["B2"][0], Q["B2"][1] - 0.13, NAME["B2"], ha="center", va="top", color=ROB["B2"])
ax.text(Q["B3"][0], Q["B3"][1] - 0.13, NAME["B3"], ha="center", va="top", color=ROB["B3"])
ax.set_aspect("equal"); ax.set_xlim(-1.0, 1.0); ax.set_ylim(-0.35, 1.2)
ax.set_xlabel("Lateral [m]"); ax.set_ylabel("Toward Alpha [m]")
ax.tick_params(direction="in", length=2, width=0.5)
ax.plot([], [], "s", color="#555555", label="22 in seam spacing"); ax.plot([], [], "s", mfc="none", mec="#555555", label="28 in seam spacing")
ax.legend(loc="upper right", frameon=False, fontsize=7, handlelength=1, borderaxespad=0.2)
fig.tight_layout(pad=0.2)
fig.savefig("../figs/fig_case2_measured.pdf")
print({k: np.round(v, 3).tolist() for k, v in Q.items()})
