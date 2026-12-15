"""Hardware formation geometry (ASA trials) and grid-measured spacing.

(a) Triangle of the three Beta robots, 30 cm centre spacing; Alpha teleoperated from a table.
(b) Y pattern: Alpha-Beta-1 30 cm, Beta-1 to each rear follower 60 cm.
(c) Nominal vs grid-measured spacing per case, from the authors' measurement log.

Robot footprints (20 x 20 cm T101 chassis) and labelled distances are to scale.
The angle between the rear arms of the Y is illustrative.
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Times", "STIX Two Text", "DejaVu Serif"],
                     "mathtext.fontset": "stix", "font.size": 7.5})
INK, GRID, MEAS = "0.15", "0.55", "#257de0"
FILL_A, FILL_B, EDGE_A, EDGE_B = "#f6d5d5", "#dbe6f3", "#b03a3a", "#2f4f74"
ROBOT = 20.0  # cm

# measured values (cm) as reported in the manuscript, Table "hardware_results"
NOM_FRONT, NOM_REAR, NOM_TRI = 30, 60, 30
ROWS = [  # label, nominal, measured_lo, measured_hi (None -> deviation band only)
    ("1  triangle side", NOM_TRI, None, None),
    ("2  front", NOM_FRONT, 31, 31), ("2  rear", NOM_REAR, 58, 58),
    ("3  front", NOM_FRONT, 28, 28), ("3  rear", NOM_REAR, 54, 55),
    ("4  front", NOM_FRONT, 31, 31), ("4  rear", NOM_REAR, 55, 55),
]
TRI_MAX_DEV = 5


def robot(ax, x, y, name, alpha=False):
    ax.add_patch(Rectangle((x - ROBOT / 2, y - ROBOT / 2), ROBOT, ROBOT, lw=0.8,
                           fc=FILL_A if alpha else FILL_B, ec=EDGE_A if alpha else EDGE_B, zorder=3))
    ax.text(x, y, name, ha="center", va="center", fontsize=7, color=INK, zorder=4)


def dim(ax, p, q, text, off=(0, 0), **kw):
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="<->", lw=0.6, color=GRID, shrinkA=0, shrinkB=0), zorder=2)
    m = (np.array(p) + np.array(q)) / 2 + np.array(off)
    ax.text(m[0], m[1], text, ha="center", va="center", fontsize=7, color=INK,
            bbox=dict(fc="white", ec="none", pad=0.6), zorder=5, **kw)


fig = plt.figure(figsize=(7.16, 2.25))
gs = fig.add_gridspec(1, 3, width_ratios=[1, 1.1, 1.5], wspace=0.42)

# (a) triangle
ax = fig.add_subplot(gs[0]); ax.set_aspect("equal"); ax.axis("off")
s = NOM_TRI; h = s * np.sqrt(3) / 2
P = {"B1": (0, 0), "B2": (-h, s / 2), "B3": (-h, -s / 2)}
for k, (x, y) in P.items(): robot(ax, x, y, k)
cen = np.mean(list(P.values()), axis=0)
for a, b in [("B2", "B3"), ("B1", "B2"), ("B1", "B3")]:
    p, q = np.array(P[a]), np.array(P[b])
    ax.plot([p[0], q[0]], [p[1], q[1]], color=GRID, lw=0.6, ls=(0, (2, 1.5)), zorder=1)
    m = (p + q) / 2; n = m - cen; n = n / np.linalg.norm(n)
    t = m + n * 21
    ax.text(t[0], t[1], "30 cm", ha="center", va="center", fontsize=7, color=INK)
robot(ax, 34, 22, "A", alpha=True)
ax.text(34, 35, "Alpha on table\n(teleoperated)", ha="center", va="bottom", fontsize=6.5, color=GRID)
ax.annotate("", xy=(36, -14), xytext=(14, -14), arrowprops=dict(arrowstyle="->", lw=0.9, color=EDGE_A))
ax.text(25, -17, "travel", fontsize=6.5, color=EDGE_A, va="top", ha="center")
ax.set_xlim(-58, 52); ax.set_ylim(-42, 56)
ax.set_title("(a) Case 1: triangle", fontsize=8)

# (b) Y
ax = fig.add_subplot(gs[1]); ax.set_aspect("equal"); ax.axis("off")
ang = np.deg2rad(40)
A, B1 = (0, 0), (-NOM_FRONT, 0)
B2 = (B1[0] - NOM_REAR * np.cos(ang), NOM_REAR * np.sin(ang))
B3 = (B1[0] - NOM_REAR * np.cos(ang), -NOM_REAR * np.sin(ang))
robot(ax, *A, "A", alpha=True); robot(ax, *B1, "B1"); robot(ax, *B2, "B2"); robot(ax, *B3, "B3")
dim(ax, A, B1, "30 cm", off=(0, 15))
dim(ax, B1, B2, "60 cm", off=(9, 7))
dim(ax, B1, B3, "60 cm", off=(9, -7))
ax.annotate("", xy=(32, -16), xytext=(8, -16), arrowprops=dict(arrowstyle="->", lw=0.9, color=EDGE_A))
ax.text(20, -19, "travel", fontsize=6.5, color=EDGE_A, va="top", ha="center")
ax.set_xlim(-90, 45); ax.set_ylim(-52, 52)
ax.set_title("(b) Cases 2–4: Y", fontsize=8)

# (c) nominal vs measured
ax = fig.add_subplot(gs[2])
y = np.arange(len(ROWS))[::-1]
for yi, (lab, nom, lo, hi) in zip(y, ROWS):
    ax.plot([nom], [yi], marker="|", ms=9, mew=1.4, color=GRID, zorder=2)
    if lo is None:
        ax.plot([nom - TRI_MAX_DEV, nom + TRI_MAX_DEV], [yi, yi], color=MEAS, lw=2, solid_capstyle="round", alpha=0.45, zorder=1)
        ax.text(nom + TRI_MAX_DEV + 1.5, yi, r"within $\pm$5", va="center", fontsize=6.5, color=INK)
    else:
        if hi > lo:
            ax.plot([lo, hi], [yi, yi], color=MEAS, lw=2.5, solid_capstyle="round", zorder=3)
        ax.plot([(lo + hi) / 2], [yi], "o", ms=4.2, color=MEAS, mec="white", mew=0.8, zorder=4)
        txt = f"{lo}" if lo == hi else f"{lo}–{hi}"
        ax.text(max(hi, nom) + 1.5, yi, txt, va="center", fontsize=6.5, color=INK)
ax.set_yticks(y); ax.set_yticklabels([r[0] for r in ROWS], fontsize=6.8)
ax.set_xlim(20, 68); ax.set_xticks([20, 30, 40, 50, 60])
ax.set_xlabel("Centre spacing [cm]")
ax.grid(axis="x", color="0.9", lw=0.5); ax.set_axisbelow(True)
for sp in ["top", "right", "left"]: ax.spines[sp].set_visible(False)
ax.spines["bottom"].set_color("0.6"); ax.tick_params(axis="y", length=0); ax.tick_params(axis="x", colors="0.35")
ax.plot([], [], marker="|", ls="none", ms=8, mew=1.4, color=GRID, label="nominal")
ax.plot([], [], "o", ms=4.2, color=MEAS, label="measured on grid")
ax.legend(loc="center", bbox_to_anchor=(0.55, 0.5), ncol=1, frameon=False, fontsize=6.8, handletextpad=0.3)
ax.set_title("(c) Spacing on the grid", fontsize=8)

here = Path(__file__).resolve().parent
out = [here / "figs" / "fig_hw_geometry", here.parent / "access_revision" / "figs" / "fig_hw_geometry"]
for o in out:
    o.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(o) + ".pdf", bbox_inches="tight", pad_inches=0.02)
fig.savefig(str(out[0]) + ".png", dpi=220, bbox_inches="tight", pad_inches=0.02)
print("ok")
