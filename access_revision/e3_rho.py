"""E3 (PROTOCOL_v2.md): compact independent check of rho on speed, broadcast rate, route length, curvature."""
from pathlib import Path
from harness import run_jobs

OUT = Path(__file__).resolve().parent / "results" / "e3"
BASE = dict(tag="E3", seed=3101, E=100, radius=0.12, slip_lo=0.99, n_unknown=0, twist="commanded", burst=4.0)
SETTINGS = {
    "nominal": {},
    "v0.1": dict(v_cruise=0.1), "v0.3": dict(v_cruise=0.3),
    "5Hz": dict(comm_every=4), "20Hz": dict(comm_every=1),
    "W5": dict(arena_W=5.0), "W10": dict(arena_W=10.0),
    "straight": dict(n_obs=0),
}


def jobs():
    J = []
    for name, s in SETTINGS.items():
        for b in [0.25, 1.0, 2.0]:
            for p in [0.2, 0.6]:
                for m in ["lpsi_zoh", "lpsi_pred"]:
                    for f in ["triangle", "Y"]:
                        J.append({**BASE, **s, "setting": name, "method": m, "form": f, "bias_deg": b, "p_loss": p})
    return J


if __name__ == "__main__":
    J = jobs(); print(len(J), "jobs", flush=True); run_jobs(J, OUT, procs=9)
