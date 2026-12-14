"""Ground-plane measurement of the Case 2 static Y from the published video (t = 34 s).

Source: 'Swarm Autobots_ Research.mp4' (YouTube -lVYkj_FrYI), static-Y clip cropped at
x 2..620, y 199..551 of the 1280x720 frame. Pixel readings were taken by hand from
ruler-overlaid zooms of that crop.

Model: pinhole camera, zero roll, looking down at a flat floor.
  lateral scale   s(y) = (y - y_h) / K          [px/cm], K = H / cos(phi)
  forward position Y(y) = B + C / (y - y_h)      [cm]   (B cancels in differences)
y_h (horizon row) and K come from the three visible track lengths (8 in = 20.3 cm chassis);
C comes from two parallel sheet seams one 22 in (55.9 cm) sheet apart.
Positions use each robot's track ground-contact row (all robots are side-on, so the
half-width offset to the robot centre is common and cancels in spacings).
"""
import numpy as np

L = 20.3                                 # chassis / track length [cm]
import os; SHEET = float(os.environ.get("SHEET", 55.9))  # seam-to-seam sheet side [cm]: 22 in = 55.9, 28 in = 71.1
CX = 309.0                               # image centre column of the crop
# hand readings [px]: (track x-left, x-right, ground-contact row)
R = {"B2": (166, 234, 310), "B3": (465, 533, 316), "B1": (332, 388, 207), "A": (335, 383, 130)}
SEAMS = (131.0, 236.0)                   # rows of two consecutive sheet seams near x = 200..360
PX = 2.0                                 # 1-sigma reading error for every pixel value

def solve(r, seams):
    rows = np.array([v[2] for v in r.values()], float)
    lens = np.array([v[1] - v[0] for v in r.values()], float)
    # lens = (row - y_h) * L / K  ->  linear fit lens = a*row + b, y_h = -b/a, K = L/a
    a, b = np.polyfit(rows, lens, 1)
    yh, K = -b / a, L / a
    C = SHEET / (1 / (seams[0] - yh) - 1 / (seams[1] - yh))
    P = {}
    for k, (xl, xr, row) in r.items():
        s = (row - yh) / K
        P[k] = np.array([((xl + xr) / 2 - CX) / s, C / (row - yh)])
    return P, yh, K, C

def spacings(P):
    d = lambda i, j: float(np.linalg.norm(P[i] - P[j]))
    rear_mid = (P["B2"] + P["B3"]) / 2
    return {"B2-B3": d("B2", "B3"), "B1-B2": d("B1", "B2"), "B1-B3": d("B1", "B3"), "A-B1": d("A", "B1"),
            "B1 ahead of rear pair": float(P["B1"][1] - rear_mid[1]),
            "B1 lateral offset from rear midpoint": float(P["B1"][0] - rear_mid[0])}

P, yh, K, C = solve(R, SEAMS)
nom = spacings(P)
rng = np.random.default_rng(0)
draws = []
for _ in range(20000):
    r = {k: tuple(np.array(v, float) + rng.normal(0, PX, 3)) for k, v in R.items()}
    sm = tuple(np.array(SEAMS) + rng.normal(0, PX, 2))
    try:
        draws.append(spacings(solve(r, sm)[0]))
    except Exception:
        pass
print(f"horizon row {yh:.0f} px, H/cos(phi) {K:.0f} cm, C {C:.0f}")
for k, v in nom.items():
    x = np.array([d[k] for d in draws]); x = x[np.isfinite(x)]
    lo, hi = np.percentile(x, [16, 84])
    print(f"{k:38s} {v:6.1f} cm   (68% range {lo:.1f} .. {hi:.1f})")
