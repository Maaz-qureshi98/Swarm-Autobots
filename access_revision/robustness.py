"""Additional matched runs. Run python3 robustness.py from access_revision."""
from pathlib import Path
from harness import run_jobs
from e1_obstacle import BASE

OUT = Path(__file__).resolve().parent / 'results' / 'robustness'
METHODS = [dict(method=m, apf_k=.15, apf_r0=.25) for m in ('pred_apf_recovery','pred_apf')]
METHODS.append(dict(method='lpsi_pred',lam=.10,r_safe=.10,plane=False))
SEEDS = (5101,5102,5103)
FORMS = ('triangle','Y')
if __name__ == '__main__':
    jobs = [dict(BASE, **c, seed=s, form=f, n_unknown=2, E=40, tag='robust')
            for s in SEEDS for f in FORMS for c in METHODS]
    run_jobs(jobs,OUT,procs=6)
