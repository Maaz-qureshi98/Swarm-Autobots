"""Runtime patches and one-condition runner for the IEEE Access revision experiments.
core.py and runner.py are not modified (see PROTOCOL.md). Each job runs in a fresh
process, so module-level patches cannot leak between jobs."""
import sys, json, math, time
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "sim"))
import core      # noqa: E402
import runner    # noqa: E402

DEG = math.pi / 180
TWIST_MODE = {"mode": "realized"}
ARENA = {"W": None}   # E3: optional arena width override (route length)


class PatchedSim(core.SwarmSim):
    """Adds the 'commanded' twist mode: the leader packet carries the leader's last
    commanded twist (the command passed to physics on the previous step, after clipping),
    as in the firmware SwarmAgent, instead of the motor-lagged realized twist."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        if ARENA["W"] is not None:          # E3 route-length factor; default None leaves E0-E2 unchanged
            self.W = ARENA["W"]
            self.reset_all()

    def physics(self, cmd):
        c = self.c
        sent = cmd.copy()
        sent[~self.alive] = 0.0
        sent[self.done] = 0.0
        sent[..., 0] = np.clip(sent[..., 0], c.v_min, c.v_max)
        sent[..., 1] = np.clip(sent[..., 1], -c.w_max, c.w_max)
        self._cmd_sent = sent
        return super().physics(cmd)

    def comm_step(self):
        before = self.last_rx.copy()
        super().comm_step()
        if TWIST_MODE["mode"] == "commanded":
            sent = getattr(self, "_cmd_sent", np.zeros((self.E, self.N, 2)))
            ee, ii = np.where(self.last_rx != before)
            if len(ee):
                js = self.bel_leader[ee, ii]
                self.pkt[ee, ii, 3:] = sent[ee, js]


_orig_control_step = core.control_step
NEAR = 0.40


def instrumented_control_step(sim, method):
    cmd, info = _orig_control_step(sim, method)
    E, N = sim.E, sim.N
    if not hasattr(sim, "_acc"):
        sim._acc = {k: np.zeros(E) for k in
                    ["age_sum", "age_n", "w2", "wn", "near_sq", "near_n", "far_sq", "far_n"]}
    a = sim._acc
    act = (~sim.done) & (sim.t > 3.0)
    fol = sim.alive & ~sim.is_leader
    m = fol & act[:, None]
    age = sim.t[:, None] - sim.last_rx
    a["age_sum"] += np.where(m, age, 0).sum(1)
    a["age_n"] += m.sum(1)
    L = sim.is_leader & sim.alive
    wl = np.where(L, sim.uact[..., 1], 0).sum(1)
    a["w2"] += np.where(act, wl ** 2, 0)
    a["wn"] += act
    e_gt, _ = core.gt_formation_error(sim)
    near = sim.ranges.min(-1) < NEAR
    a["near_sq"] += np.where(m & near, e_gt ** 2, 0).sum(1)
    a["near_n"] += (m & near).sum(1)
    a["far_sq"] += np.where(m & ~near, e_gt ** 2, 0).sum(1)
    a["far_n"] += (m & ~near).sum(1)
    return cmd, info


NOMINAL = {k: getattr(core.Cfg, k) for k in
           ["R", "compass_bias_std", "slip_v", "cbf_lam", "r_safe_us", "r_safe_ir", "cbf_plane",
            "v_cruise", "comm_every"]}
runner.SwarmSim = PatchedSim
runner.control_step = instrumented_control_step
core.METHODS["pred_apf_recovery"] = dict(base="lpsi", pred=True, cbf=False, apf=True,
                                         shared_recovery=True)


def run_condition(job):
    """job: dict with method, form, seed, E, p_loss, burst, n_unknown, radius, twist,
    and optional bias_deg, slip_lo, n_obs, scale, lam, r_safe, plane, apf_k, apf_r0."""
    c = core.Cfg
    for k, v in NOMINAL.items():          # reset every patched field before each job
        setattr(c, k, v)
    TWIST_MODE["mode"] = job.get("twist", "commanded")
    c.R = job.get("radius", 0.12)
    if job.get("bias_deg") is not None:
        c.compass_bias_std = job["bias_deg"] * DEG
    if job.get("slip_lo") is not None:
        c.slip_v = (job["slip_lo"], 1.0)
    if job.get("lam") is not None:
        c.cbf_lam = job["lam"]
    if job.get("r_safe") is not None:
        c.r_safe_us = c.r_safe_ir = job["r_safe"]
    c.cbf_plane = bool(job.get("plane", False))
    if job.get("v_cruise") is not None:
        c.v_cruise = job["v_cruise"]
    if job.get("comm_every") is not None:
        c.comm_every = job["comm_every"]
    ARENA["W"] = job.get("arena_W")
    core.apf_correction.__defaults__ = (None, job.get("apf_k", 0.03), job.get("apf_r0", 0.35))
    scale = job.get("scale", 0.5)
    core.formation.__defaults__ = (scale,)
    kw = dict(E=job["E"], N=4, form=job["form"], p_loss=job["p_loss"], burst=job["burst"],
              seed=job["seed"], n_unknown=job["n_unknown"])
    if job.get("n_obs") is not None:
        kw["n_obs"] = job["n_obs"]
    t0 = time.perf_counter()
    out, sim, _ = runner.run(job["method"], **kw)
    a = sim._acc
    path_len = np.array([np.linalg.norm(np.diff(P, axis=0), axis=1).sum() for P in sim.paths])
    off = core.formation(job["form"], 4)
    qbar = float(np.linalg.norm(off[1:], axis=1).mean())
    res = dict(job=job, elapsed_s=time.perf_counter() - t0, qbar=qbar,
               metrics={k: np.asarray(out[k], float).tolist() for k in
                        ["rmse_gt", "rmse_est", "success", "collisions", "contact_time",
                         "reached", "goal_time", "final_gt"]},
               inst=dict(mean_age=(a["age_sum"] / np.maximum(a["age_n"], 1)).tolist(),
                         w_rms=np.sqrt(a["w2"] / np.maximum(a["wn"], 1)).tolist(),
                         path_len=path_len.tolist(),
                         rmse_near=np.where(a["near_n"] > 0, np.sqrt(a["near_sq"] / np.maximum(a["near_n"], 1)), np.nan).tolist(),
                         rmse_far=np.sqrt(a["far_sq"] / np.maximum(a["far_n"], 1)).tolist(),
                         near_frac=(a["near_n"] / np.maximum(a["near_n"] + a["far_n"], 1)).tolist()))
    return res


def job_name(job):
    keys = ["tag", "method", "form", "twist", "seed", "E", "p_loss", "burst", "n_unknown", "radius",
            "bias_deg", "slip_lo", "n_obs", "scale", "lam", "r_safe", "plane", "apf_k", "apf_r0",
            "v_cruise", "comm_every", "arena_W"]
    return "_".join(str(job.get(k)) for k in keys).replace(" ", "") + ".json"


def _worker(args):
    job, outdir = args
    dest = Path(outdir) / job_name(job)
    if dest.exists():
        return dest.name, "cached"
    res = run_condition(job)
    tmp = dest.with_suffix(".tmp")
    tmp.write_text(json.dumps(res, allow_nan=True))
    tmp.rename(dest)
    return dest.name, round(res["elapsed_s"], 1)


def run_jobs(jobs, outdir, procs=8):
    import multiprocessing as mp
    Path(outdir).mkdir(parents=True, exist_ok=True)
    ctx = mp.get_context("spawn")
    with ctx.Pool(procs, maxtasksperchild=1) as pool:
        for i, (name, t) in enumerate(pool.imap_unordered(_worker, [(j, str(outdir)) for j in jobs])):
            print(f"[{i + 1}/{len(jobs)}] {name} {t}", flush=True)


def load(outdir):
    return [json.loads(p.read_text()) for p in sorted(Path(outdir).glob("*.json"))]
